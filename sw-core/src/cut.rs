//! A vehicle document cut into vehicles, as the original's spawn cuts it.
//!
//! `reference/notes/read_drive_logic.md` 3.4, 3.5 and 3.7 are the reading
//! this follows. The bodies of a document are numbered by group
//! (`sub_1403D99C0`): a walk from each body not yet in a group, in the
//! document's order, over what joins one body to another, and only that:
//!
//! * the two halves of a joint (class 7) or of a winch (class 20) - the
//!   pairs the loader makes, [`crate::joint::pairs`];
//! * a flexible ammunition belt (`gun_belt_flex*`: class 44, `weapon_type`
//!   3, `weapon_belt_type` 4) or a coal chute (`steam_coal_flex`: class 53,
//!   `steam_component_type` 14): the body of the other end of the last
//!   rope link (type 8) one of whose ends is that component.
//!
//! Connectors of every kind, ropes players hang, magnets, touching faces,
//! wires and pipes join nothing. Group 0 holds body 0; the groups are
//! numbered in the order of their lowest body.
//!
//! The spawn (`sub_140460E20`, `sub_1405FF0A0`) then makes one vehicle of
//! each group, in group order: its bodies in the document's order, and the
//! links whose **first** end (the output) lies in one of them - the first
//! body of the document whose component lookup (`sub_1403BB080`) finds the
//! link's first voxel. The second end is not looked at: a link whose
//! second end is in another group goes with its first end and is never
//! connected there (`sub_1403DA830` finds no slot for it), so its input
//! reads nothing. The static flag goes to group 0 only.
//!
//! [`Cut::documents`] writes each group as a document of its own, which is
//! what the vehicle of that group is from then on: what it is built from,
//! what clients are sent of it, what is saved of it.

use std::collections::VecDeque;
use crate::cells::CellGrid;
use std::sync::Arc;

use crate::blueprint::Blueprint;
use crate::definition::{Catalog, ComponentDefinition, CLASS_MICROPROCESSOR};
use crate::xml;

/// The link type of a rope (`logic_node_link` type 8).
pub const LINK_ROPE: u32 = 8;
/// The classes of guns' parts and of steam engines' parts.
pub const CLASS_WEAPON: u32 = 44;
pub const CLASS_STEAM: u32 = 53;

/// Whether a component joins its body to the other end of its rope link:
/// a flexible belt (`def+10504 == 3 && def+10512 == 4`) or a coal chute
/// (`def+11412 == 14`).
pub fn joins_by_rope(kind: &ComponentDefinition) -> bool {
    (kind.class == CLASS_WEAPON && kind.weapon_type == 3 && kind.weapon_belt_type == 4) || (kind.class == CLASS_STEAM && kind.steam_component_type == 14)
}

/// The groups of a document's bodies.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Cut {
    /// For each body, its group.
    pub group_of: Vec<usize>,
    /// How many groups.
    pub count: usize,
    /// For each link of the document, the group it goes with: that of the
    /// body its first end is in; `None` when no body has a component there.
    pub link_group: Vec<Option<usize>>,
}

/// For each cell of the shared grid, the component in it: the first body
/// of the document with a component there, and the first such component
/// of that body. Components of kinds the catalog does not have are not
/// there.
pub fn cells(plan: &Blueprint, kinds: &[Vec<Option<Arc<ComponentDefinition>>>]) -> CellGrid<(u32, u32)> {
    let mut cells = CellGrid::new((u32::MAX, u32::MAX));
    for (b, (body, kinds)) in plan.bodies.iter().zip(kinds).enumerate() {
        for (c, (component, kind)) in body.components.iter().zip(kinds).enumerate() {
            let Some(kind) = kind else { continue };
            if kind.class == CLASS_MICROPROCESSOR {
                let [width, length] = component.chip.unwrap_or([1, 1]).map(|n| n.clamp(1, 64) as i32);
                for x in 0..width {
                    for z in 0..length {
                        cells.or_insert(component.place([x, 0, z]), (b as u32, c as u32));
                    }
                }
            } else {
                for voxel in &kind.voxels {
                    cells.or_insert(component.place(voxel.position), (b as u32, c as u32));
                }
            }
        }
    }
    cells
}

/// The bodies that flexible belts and coal chutes join: (the body of the
/// belt, the body at the other end of its last rope link), in the order of
/// the belts in the document. `cells` as [`cells`] makes them.
pub fn rope_joins(plan: &Blueprint, kinds: &[Vec<Option<Arc<ComponentDefinition>>>], cells: &CellGrid<(u32, u32)>) -> Vec<(usize, usize)> {
    let at = |cell| cells.get(cell).map(|(b, c)| (b as usize, c as usize));
    let ropes: Vec<(Option<(usize, usize)>, Option<(usize, usize)>)> =
        plan.links.iter().filter(|l| l.kind == LINK_ROPE).map(|l| (at(l.from), at(l.to))).collect();
    let mut joins = Vec::new();
    if ropes.is_empty() {
        return joins;
    }
    for (b, kinds) in kinds.iter().enumerate() {
        for (c, kind) in kinds.iter().enumerate() {
            if !kind.as_ref().is_some_and(|k| joins_by_rope(k)) {
                continue;
            }
            let me = Some((b, c));
            let other = ropes.iter().rev().find_map(|(from, to)| match (*from == me, *to == me) {
                (true, _) => Some(*to),
                (_, true) => Some(*from),
                _ => None,
            });
            if let Some(Some((other, _))) = other {
                joins.push((b, other));
            }
        }
    }
    joins
}

impl Cut {
    /// The groups of a document (`sub_1403D99C0`), and where its links go.
    pub fn of(plan: &Blueprint, catalog: &mut Catalog) -> Cut {
        let count = plan.bodies.len();
        let kinds: Vec<Vec<Option<Arc<ComponentDefinition>>>> =
            plan.bodies.iter().map(|body| body.components.iter().map(|c| catalog.get(&c.definition).ok()).collect()).collect();
        // From a body to the bodies it reaches: the partner of each of its
        // joint halves (both halves name each other), and the far end of
        // each of its belts.
        let mut edges: Vec<Vec<usize>> = vec![Vec::new(); count];
        for pair in crate::joint::pairs(plan, catalog) {
            if pair.a.0 != pair.b.0 {
                edges[pair.a.0].push(pair.b.0);
                edges[pair.b.0].push(pair.a.0);
            }
        }
        let needs_cells = count > 1 || !plan.links.is_empty();
        let cells = if needs_cells { cells(plan, &kinds) } else { CellGrid::new((u32::MAX, u32::MAX)) };
        for (from, to) in rope_joins(plan, &kinds, &cells) {
            edges[from].push(to);
        }
        let mut group_of = vec![usize::MAX; count];
        let mut groups = 0;
        let mut queue = VecDeque::new();
        for start in 0..count {
            if group_of[start] != usize::MAX {
                continue;
            }
            group_of[start] = groups;
            queue.push_back(start);
            while let Some(body) = queue.pop_front() {
                for &next in &edges[body] {
                    if group_of[next] == usize::MAX {
                        group_of[next] = groups;
                        queue.push_back(next);
                    }
                }
            }
            groups += 1;
        }
        let link_group = if groups > 1 { plan.links.iter().map(|l| cells.get(l.from).map(|(b, _)| group_of[b as usize])).collect() } else { vec![Some(0); plan.links.len()] };
        Cut { group_of, count: groups, link_group }
    }

    /// The bodies of group `g`, in the document's order.
    pub fn bodies(&self, g: usize) -> Vec<usize> {
        (0..self.group_of.len()).filter(|b| self.group_of[*b] == g).collect()
    }

    /// What [`Blueprint::parse`] reads of each of [`Cut::documents`], in
    /// group order, made of the whole document's reading
    /// ([`Blueprint::part`]): the group's bodies, the links that go with
    /// it, the static flag for group 0 only.
    pub fn plans(&self, plan: &Blueprint) -> Vec<Blueprint> {
        (0..self.count).map(|g| plan.part(&self.bodies(g), |link| self.link_group.get(link) == Some(&Some(g)), g == 0 && plan.is_static)).collect()
    }

    /// Each group as a document of its own, in group order: the
    /// document's text with the bodies of the other groups and the links
    /// that do not go with this one left out, and, after group 0, the
    /// static flag off. Everything else is kept as it is written.
    pub fn documents(&self, text: &str) -> Result<Vec<String>, String> {
        let spans = Spans::of(text)?;
        if spans.bodies.len() != self.group_of.len() || spans.links.len() != self.link_group.len() {
            return Err(format!(
                "the document's text has {} bodies and {} links where its reading has {} and {}",
                spans.bodies.len(),
                spans.links.len(),
                self.group_of.len(),
                self.link_group.len()
            ));
        }
        // The text in order: what every vehicle has, and what only one has.
        let mut pieces: Vec<(usize, usize, Owner)> = Vec::new();
        let mut kept = 0;
        fn put(pieces: &mut Vec<(usize, usize, Owner)>, from: usize, to: usize, owner: Owner) {
            if to > from {
                pieces.push((from, to, owner));
            }
        }
        let mut marks: Vec<(usize, usize, Owner)> = Vec::new();
        if let Some((from, to)) = spans.is_static {
            marks.push((from, to, Owner::Static));
        }
        // Each element with the white space before it, unless it is the
        // first of its list.
        for (list, owners) in [(&spans.bodies, self.group_of.iter().map(|g| Some(*g)).collect::<Vec<_>>()), (&spans.links, self.link_group.clone())] {
            for (i, ((from, to), owner)) in list.iter().zip(owners).enumerate() {
                let from = if i == 0 { *from } else { list[i - 1].1 };
                marks.push((from, *to, owner.map_or(Owner::Nobody, Owner::Group)));
            }
        }
        marks.sort_by_key(|m| m.0);
        for (from, to, owner) in marks {
            if from < kept {
                return Err("the document's elements overlap".into());
            }
            put(&mut pieces, kept, from, Owner::Everyone);
            put(&mut pieces, from, to, owner);
            kept = to;
        }
        put(&mut pieces, kept, text.len(), Owner::Everyone);
        let shared: usize = pieces.iter().filter(|p| p.2 == Owner::Everyone).map(|p| p.1 - p.0).sum();
        let mut out: Vec<String> = (0..self.count).map(|_| String::with_capacity(shared)).collect();
        for &(from, to, owner) in &pieces {
            let part = &text[from..to];
            match owner {
                Owner::Everyone => out.iter_mut().for_each(|o| o.push_str(part)),
                Owner::Group(g) => out[g].push_str(part),
                Owner::Nobody => {}
                Owner::Static => {
                    for (g, o) in out.iter_mut().enumerate() {
                        o.push_str(if g == 0 { part } else { "false" });
                    }
                }
            }
        }
        Ok(out)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Owner {
    Everyone,
    Group(usize),
    Nobody,
    /// The value of the root's `is_static`.
    Static,
}

/// Where the elements the cut moves are in a document's text, as byte
/// ranges: each body of `vehicle/bodies`, each link of
/// `vehicle/logic_node_links`, and the value of the root's `is_static`.
#[derive(Debug, Default)]
struct Spans {
    bodies: Vec<(usize, usize)>,
    links: Vec<(usize, usize)>,
    is_static: Option<(usize, usize)>,
}

impl Spans {
    fn of(text: &str) -> Result<Spans, String> {
        let base = text.as_ptr() as usize;
        let at = |s: &str| s.as_ptr() as usize - base;
        // The end of a tag: past its last attribute's value, the `>`.
        let end_of = |tag: &xml::Tag| -> Result<usize, String> {
            let after = match tag.attributes.last() {
                Some((_, value)) => at(value) + value.len() + 1,
                None => at(tag.name) + tag.name.len(),
            };
            text[after..].find('>').map(|i| after + i + 1).ok_or_else(|| "the document ends inside a tag".to_owned())
        };
        let mut spans = Spans::default();
        let mut path: Vec<&str> = Vec::new();
        // The element being taken: its list, start and depth.
        let mut open: Option<(bool, usize, usize)> = None;
        for tag in xml::tags(text)? {
            if !tag.opens {
                if path.pop() != Some(tag.name) {
                    return Err(format!("the document closes <{}> where it is not open", tag.name));
                }
                if let Some((is_body, from, depth)) = open {
                    if path.len() == depth {
                        let to = end_of(&tag)?;
                        if is_body { spans.bodies.push((from, to)) } else { spans.links.push((from, to)) };
                        open = None;
                    }
                }
                continue;
            }
            let start = at(tag.name) - 1;
            match (&path[..], tag.name) {
                ([], "vehicle") => {
                    if let Some(value) = tag.get("is_static").filter(|v| *v == "true") {
                        spans.is_static = Some((at(value), at(value) + value.len()));
                    }
                }
                (["vehicle", "bodies"], "body") | (["vehicle", "logic_node_links"], "logic_node_link") => {
                    let is_body = tag.name == "body";
                    if tag.closes {
                        let to = end_of(&tag)?;
                        if is_body { spans.bodies.push((start, to)) } else { spans.links.push((start, to)) };
                    } else {
                        open = Some((is_body, start, path.len()));
                    }
                }
                _ => {}
            }
            if !tag.closes {
                path.push(tag.name);
            }
        }
        Ok(spans)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::definition::{LogicNode, Voxel};

    fn cell(position: [i32; 3]) -> Voxel {
        Voxel { position, flags: 1, shape: 0 }
    }

    fn catalog() -> Catalog {
        let mut catalog = Catalog::empty();
        catalog.insert("01_block", ComponentDefinition { class: 0, mass: 1.0, voxels: vec![cell([0; 3])], ..Default::default() });
        let node = |kind: u32, is_output: bool| LogicNode { kind, is_output, position: [0; 3] };
        catalog.insert("button", ComponentDefinition { class: 8, mass: 1.0, voxels: vec![cell([0; 3])], nodes: vec![node(0, true)], ..Default::default() });
        catalog.insert("lamp", ComponentDefinition { class: 9, mass: 1.0, voxels: vec![cell([0; 3])], nodes: vec![node(0, false)], ..Default::default() });
        // A pivot: the "a" half names the cell above it.
        catalog.insert(
            "pivot_a",
            ComponentDefinition { class: 7, flags: 0x40, mass: 1.0, voxels: vec![cell([0; 3])], voxel_location_child: [0, 1, 0], ..Default::default() },
        );
        catalog.insert("pivot_b", ComponentDefinition { class: 7, flags: 0x80, mass: 1.0, voxels: vec![cell([0; 3])], ..Default::default() });
        catalog.insert("belt", ComponentDefinition { class: CLASS_WEAPON, weapon_type: 3, weapon_belt_type: 4, mass: 1.0, voxels: vec![cell([0; 3])], ..Default::default() });
        catalog
    }

    /// A document of bodies, each a list of (definition, voxel), and links
    /// (type, from, to).
    fn document(is_static: bool, bodies: &[&[(&str, [i32; 3])]], links: &[(u32, [i32; 3], [i32; 3])]) -> String {
        let mut text = format!("<?xml version=\"1.0\"?>\n<vehicle data_version=\"3\" is_static=\"{is_static}\" bodies_id=\"9\">\n<authors/>\n<bodies>\n");
        for (b, components) in bodies.iter().enumerate() {
            text += &format!("<body unique_id=\"{}\">\n<components>\n", b + 1);
            for (d, [x, y, z]) in components.iter() {
                text += &format!("<c d=\"{d}\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>\n");
            }
            text += "</components>\n</body>\n";
        }
        text += "</bodies>\n<logic_node_links>\n";
        for (kind, [a, b, c], [d, e, f]) in links {
            text += &format!("<logic_node_link type=\"{kind}\">\n<voxel_pos_0 x=\"{a}\" y=\"{b}\" z=\"{c}\"/>\n<voxel_pos_1 x=\"{d}\" y=\"{e}\" z=\"{f}\"/>\n</logic_node_link>\n");
        }
        text += "</logic_node_links>\n</vehicle>\n";
        text
    }

    #[test]
    fn bodies_joined_by_a_joint_are_one_group_and_the_rest_are_cut_off_in_order() {
        // Body 0 and 2 joined by a pivot; 1 and 3 alone; 3 a belt to 1.
        let text = document(
            true,
            &[&[("pivot_a", [0, 0, 0]), ("button", [5, 0, 0])], &[("lamp", [9, 0, 0])], &[("pivot_b", [0, 1, 0]), ("lamp", [6, 0, 0])], &[("belt", [12, 0, 0])]],
            &[(0, [5, 0, 0], [9, 0, 0]), (0, [5, 0, 0], [6, 0, 0]), (LINK_ROPE, [12, 0, 0], [9, 0, 0]), (0, [40, 0, 0], [6, 0, 0])],
        );
        let plan = Blueprint::parse(&text).unwrap();
        let cut = Cut::of(&plan, &mut catalog());
        // The belt on body 3 reaches body 1, which is grouped before it:
        // the walk from body 1 does not go back along the belt.
        assert_eq!((cut.group_of.clone(), cut.count), (vec![0, 1, 0, 2], 3));
        assert_eq!(cut.link_group, [Some(0), Some(0), Some(2), None]);
        let docs = cut.documents(&text).unwrap();
        let read: Vec<Blueprint> = docs.iter().map(|d| Blueprint::parse(d).unwrap()).collect();
        // What the whole document's reading makes of each is its reading.
        assert_eq!(cut.plans(&plan), read);
        assert_eq!(read.iter().map(|p| p.bodies.len()).collect::<Vec<_>>(), [2, 1, 1]);
        assert_eq!(read.iter().map(|p| p.is_static).collect::<Vec<_>>(), [true, false, false]);
        assert_eq!(read[0].bodies.iter().map(|b| b.unique_id).collect::<Vec<_>>(), [1, 3]);
        // Both links of the button go with body 0, the one to body 1 too:
        // its second end is in no body of that vehicle.
        assert_eq!(read[0].links.len(), 2);
        assert_eq!(read[1].links.len(), 0);
        assert_eq!(read[2].links.len(), 1);
        // A document of one group is not cut.
        let one = document(false, &[&[("pivot_a", [0, 0, 0])], &[("pivot_b", [0, 1, 0])]], &[]);
        let cut = Cut::of(&Blueprint::parse(&one).unwrap(), &mut catalog());
        assert_eq!((cut.count, cut.documents(&one).unwrap()), (1, vec![one.clone()]));
    }

    /// The game's preset and mission vehicles that are cut (`SW_GAME_ROM`):
    /// what the whole reading makes of each part is the part's reading.
    #[test]
    fn the_parts_of_the_games_vehicles_read_as_their_documents() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::Path::new(&rom);
        let mut catalog = Catalog::new(rom.join("data/definitions"));
        let (mut folders, mut cut_ones) = (vec![rom.join("data/preset_vehicles_advanced"), rom.join("data/missions")], 0);
        while let Some(folder) = folders.pop() {
            let Ok(entries) = std::fs::read_dir(&folder) else { continue };
            for path in entries.flatten().map(|e| e.path()) {
                if path.is_dir() {
                    folders.push(path);
                    continue;
                }
                if path.extension().is_none_or(|e| e != "xml") {
                    continue;
                }
                let text = String::from_utf8_lossy(&std::fs::read(&path).unwrap()).into_owned();
                let Ok(plan) = Blueprint::parse(&text) else { continue };
                let cut = Cut::of(&plan, &mut catalog);
                if cut.count < 2 {
                    continue;
                }
                let Ok(docs) = cut.documents(&text) else { continue };
                let read: Vec<Blueprint> = docs.iter().map(|d| Blueprint::parse(d).unwrap()).collect();
                assert!(cut.plans(&plan) == read, "{}", path.display());
                cut_ones += 1;
            }
        }
        println!("cut: {cut_ones} of the game's vehicles are cut, each part read alike");
    }

    #[test]
    fn a_belt_joins_its_body_to_the_far_end_of_its_last_rope() {
        let text = document(false, &[&[("belt", [0, 0, 0])], &[("01_block", [3, 0, 0])], &[("01_block", [6, 0, 0])]], &[(LINK_ROPE, [0, 0, 0], [6, 0, 0]), (LINK_ROPE, [3, 0, 0], [0, 0, 0])]);
        let cut = Cut::of(&Blueprint::parse(&text).unwrap(), &mut catalog());
        assert_eq!((cut.group_of, cut.count), (vec![0, 0, 1], 2));
    }

    #[test]
    fn self_closing_bodies_and_links_are_cut_too() {
        let text = "<vehicle><bodies><body unique_id=\"1\"><components><c d=\"01_block\"/></components></body><body unique_id=\"2\"/></bodies><logic_node_links/></vehicle>";
        let plan = Blueprint::parse(text).unwrap();
        let cut = Cut::of(&plan, &mut catalog());
        assert_eq!(cut.count, 2);
        let docs = cut.documents(text).unwrap();
        assert_eq!(cut.plans(&plan), docs.iter().map(|d| Blueprint::parse(d).unwrap()).collect::<Vec<_>>());
        assert_eq!(docs[1], "<vehicle><bodies><body unique_id=\"2\"/></bodies><logic_node_links/></vehicle>");
    }
}
