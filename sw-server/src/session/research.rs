//! Researches: request 70 `begin_research` and what follows, read in
//! v1.15.33 and compared with the original's server (its answers are the
//! numbers of the tests below).
//!
//! The tree is built in the original's code (`sub_1403C73E0`), and is
//! `research.txt` here. A technology can be begun when what it is under is
//! done, a component when it is not unlocked though its technology is done;
//! one research at a time, for research points and then for time:
//! 18000 ticks for each of its parts and more, an hour for the helicopters.
//! It goes on whether anybody is in the game or not. Its end unlocks its
//! components, for which the spawn at a workbench asks
//! ([`Sessions::charge_spawn`]) when the settings do not unlock them all.

use std::sync::LazyLock;

use sw_core::definition::ComponentDefinition;

use super::*;

/// A research's kind on the wire: a technology by its id, a component by its
/// name.
const TECHNOLOGY: u32 = 0;
const COMPONENT: u32 = 1;

/// The ticks of a part (`sub_1403D61F0`).
const PART_TICKS: u32 = 18_000;

struct Technology {
    id: u32,
    /// The place of the technology it is under, and how many are above it.
    parent: Option<usize>,
    depth: u32,
    /// In research points, where the tree says it.
    cost: Option<i32>,
    components: Vec<&'static str>,
}

struct Tree {
    technologies: Vec<Technology>,
    /// What every world starts with.
    start: Vec<&'static str>,
}

static TREE: LazyLock<Tree> = LazyLock::new(|| {
    let mut tree = Tree { technologies: Vec::new(), start: Vec::new() };
    for line in include_str!("research.txt").lines().filter(|l| !l.starts_with('#')) {
        let mut words = line.split_ascii_whitespace();
        let mut number = || words.next().and_then(|w| w.parse::<u32>().ok());
        let (id, above, cost) = (number(), number(), number());
        let components = words.collect();
        let Some(id) = id else {
            tree.start = components;
            continue;
        };
        let parent = above.map(|above| tree.technologies.iter().position(|t| t.id == above).expect("a parent stands before what is under it"));
        let depth = parent.map_or(0, |p| tree.technologies[p].depth + 1);
        tree.technologies.push(Technology { id, parent, depth, cost: cost.map(|c| c as i32), components });
    }
    tree
});

/// The research under way (`W+767928`, `{kind, name, id, ticks}`).
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Begun {
    kind: u32,
    id: u32,
    name: Vec<u8>,
    /// The ticks of it by the world's clock, those of this tick with them:
    /// clients are told of those before it.
    ticks: u32,
    /// The ticks it takes; `None` until they are worked out, for one a save
    /// brought.
    takes: Option<u32>,
}

impl Begun {
    /// `went`: how far the clock went in this tick.
    fn event(&self, went: u32) -> Event {
        Event::AddLocalResearch { kind: self.kind, id: self.id, name: self.name.clone(), ticks: self.ticks.saturating_sub(went) }
    }

    /// What a joining client is told of it, and what a save keeps.
    pub(super) fn item(&self, went: u32) -> Option<PoolItem> {
        self.event(went).to_item().ok()
    }
}

/// A place in the tree.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Node {
    Technology(usize),
    /// The name, and the technology that unlocks it (`None`: the start).
    Component(&'static str, Option<usize>),
}

/// What is unlocked, as the world's events 122 and 128 have it.
pub(super) struct Unlocked<'a> {
    technologies: Vec<u32>,
    /// Event 128, a count and then `{name, flag}`: looked through where it
    /// is, as any client can ask for this at any rate. `None`: the world
    /// says nothing of components.
    components: Option<&'a [u8]>,
    /// [`World::researched`].
    researched: &'a [String],
}

impl Unlocked<'_> {
    pub(super) fn of(world: &World) -> Unlocked<'_> {
        Unlocked {
            technologies: match world.recorded(122).and_then(|b| Event::decode_body(122, &mut sw_proto::Reader::new(b))) {
                Some(Event::SetUnlockedResearch { ids }) => ids,
                _ => Vec::new(),
            },
            components: world.recorded(128),
            researched: world.researched(),
        }
    }

    /// A component's flag in event 128; `None` for one it does not have.
    fn listed(&self, name: &str) -> Option<bool> {
        let mut rest = self.components?.get(2..)?;
        while let Some((len, after)) = rest.split_first_chunk::<2>() {
            let len = usize::from(u16::from_le_bytes(*len));
            let (of, flag) = (after.get(..len)?, *after.get(len)?);
            if of.eq_ignore_ascii_case(name.as_bytes()) {
                return Some(flag == 1);
            }
            rest = &after[len + 1..];
        }
        None
    }

    fn technology(&self, place: Option<usize>) -> bool {
        place.is_none_or(|p| self.technologies.contains(&TREE.technologies[p].id))
    }

    /// The dynamic flag of a definition (`definition+624`,
    /// `sub_1403D5040`). Event 128 has it but for the definitions with flag
    /// 0x80, 0x800 or 0x20000000: those follow the tree, and hidden ones are
    /// never unlocked with their technology (`sub_1406473B0`), only by a
    /// research of their own.
    pub(super) fn component(&self, name: &str, definition: &ComponentDefinition) -> bool {
        if self.components.is_none() {
            return true;
        }
        self.listed(name).unwrap_or_else(|| {
            self.researched.iter().any(|r| r.eq_ignore_ascii_case(name))
                || !hidden(name, Some(definition)) && component(name.as_bytes(), true).is_some_and(|(_, under)| self.technology(under))
        })
    }
}

/// `sub_1403D2940`: what a technology does not unlock.
fn hidden(name: &str, definition: Option<&ComponentDefinition>) -> bool {
    definition.is_none_or(|d| name == "microprocessor" || d.flags & 0x2000_0800 != 0)
}

/// A component of the tree and its technology: by the name exactly
/// (`sub_1403D2780`), or without regard to its case.
fn component(name: &[u8], any_case: bool) -> Option<(&'static str, Option<usize>)> {
    let same = |n: &&&str| if any_case { n.as_bytes().eq_ignore_ascii_case(name) } else { n.as_bytes() == name };
    let of = TREE.technologies.iter().enumerate().map(|(i, t)| (Some(i), &t.components));
    std::iter::once((None, &TREE.start)).chain(of).find_map(|(under, names)| Some((*names.iter().find(same)?, under)))
}

/// Whether a component that event 128 lists is unlocked by the technologies
/// that are done, at a start (`sub_1403D6050`): all but the microprocessor,
/// the one of them that is [`hidden`].
pub(crate) fn unlocked_with(name: &str, done: &[u32]) -> bool {
    name != "microprocessor" && matches!(component(name.as_bytes(), true), Some((_, Some(under))) if done.contains(&TREE.technologies[under].id))
}

fn find(kind: u32, id: u32, name: &[u8]) -> Option<Node> {
    match kind {
        TECHNOLOGY => TREE.technologies.iter().position(|t| t.id == id).map(Node::Technology),
        COMPONENT => component(name, false).map(|(name, under)| Node::Component(name, under)),
        _ => None,
    }
}

/// The definition a name of the tree is of (`sub_1403D53F0`).
fn definition(catalog: &mut Catalog, name: &str) -> Option<std::sync::Arc<ComponentDefinition>> {
    catalog.get(&name.to_ascii_lowercase()).ok()
}

/// A technology is hidden when all under it is.
fn hidden_technology(catalog: &mut Catalog, place: usize) -> bool {
    TREE.technologies[place].components.iter().all(|name| hidden(name, definition(catalog, name).as_deref()))
        && (0..TREE.technologies.len()).filter(|&t| TREE.technologies[t].parent == Some(place)).all(|t| hidden_technology(catalog, t))
}

/// What a research costs in points, and the ticks it takes
/// (`sub_1403D61F0`): from how deep it lies, how many things that are not
/// hidden it has, and the price of the components among them.
fn cost_and_ticks(catalog: &mut Catalog, node: Node) -> (i32, u32) {
    let (depth, given, parts, price) = match node {
        Node::Component(_, under) => (under.map_or(0, |t| TREE.technologies[t].depth + 1), None, 0, 0),
        Node::Technology(place) => {
            let technology = &TREE.technologies[place];
            let mut seen = Vec::new();
            for name in &technology.components {
                if let Some(d) = definition(catalog, name).filter(|d| !hidden(name, Some(d))) {
                    seen.push(d.value);
                }
            }
            let under = (0..TREE.technologies.len()).filter(|&t| TREE.technologies[t].parent == Some(place));
            let under = under.filter(|&t| !hidden_technology(catalog, t)).count() as u32;
            (technology.depth, technology.cost, seen.len() as u32 + under, seen.iter().fold(0u32, |a, v| a.wrapping_add(*v)))
        }
    };
    let cost = given.unwrap_or(((depth + 1) * (price.min(1000) / 100).max(1)) as i32);
    (cost, PART_TICKS * ((depth + 1) * parts.max(1) + 2))
}

impl Sessions {
    /// Request 70 `begin_research` (`u32@16` the kind, `u32@20` the id,
    /// `str@24` the name; `sub_140651D00`): nothing unless it is there,
    /// locked with what is above it done, none is under way and the points
    /// are enough. Then the points are paid, and everybody is told of it
    /// (event 125) and of what is left (event 98).
    pub(super) fn begin_research(&mut self, index: usize, body: &[u8]) {
        let mut r = sw_proto::Reader::new(body);
        let (Some(kind), Some(id)) = (r.u32(), r.u32()) else { return };
        let Some(node) = find(kind, id, &r.string()) else { return };
        if self.begun.is_some() {
            return;
        }
        let (Some(world), Some(catalog)) = (&self.world, &mut self.catalog) else { return };
        let unlocked = Unlocked::of(world);
        let (done, open) = match node {
            Node::Technology(place) => (unlocked.technology(Some(place)), unlocked.technology(TREE.technologies[place].parent)),
            Node::Component(name, under) => {
                let name = name.to_ascii_lowercase();
                (unlocked.listed(&name).unwrap_or_else(|| catalog.get(&name).is_ok_and(|d| unlocked.component(&name, &d))), unlocked.technology(under))
            }
        };
        if done || !open {
            return;
        }
        let (cost, takes) = cost_and_ticks(catalog, node);
        if (self.research as i32) < cost {
            return;
        }
        let (id, name) = match node {
            Node::Technology(_) => (id, Vec::new()),
            Node::Component(name, _) => (0, name.as_bytes().to_vec()),
        };
        // The tick it begins in counts.
        let begun = Begun { kind, id, name, ticks: self.clock_went, takes: Some(takes) };
        self.info(format!("{} began a research ({}) for {cost} point(s)", self.peers[index].label(), named(&begun)));
        self.tell_everyone(&begun.event(self.clock_went));
        if let Some(world) = &mut self.world {
            world.set_research(begun.item(self.clock_went));
        }
        self.begun = Some(begun);
        let left = self.set_currency(i64::from(self.money as i32), Some(i64::from((self.research as i32).wrapping_sub(cost))));
        self.tell_everyone(&left);
    }

    /// The research under way in a world that was recorded or saved.
    pub(super) fn research_from_world(&mut self) {
        let event = self.world.as_ref().and_then(|w| w.recorded(125)).and_then(|b| Event::decode_body(125, &mut sw_proto::Reader::new(b)));
        self.begun = match event {
            Some(Event::AddLocalResearch { kind, id, name, ticks }) => Some(Begun { kind, id, name, ticks, takes: None }),
            _ => None,
        };
    }

    /// A tick of the research under way (`sub_1403D4C30`), as many as the
    /// world's clock goes on by (`sub_14060ACB0`): over its time it
    /// is no longer under way (event 126) and done (event 127).
    pub(super) fn research_step(&mut self) {
        let rate = self.clock_rate();
        let Some(begun) = &mut self.begun else { return };
        begun.ticks = begun.ticks.wrapping_add(rate);
        if begun.takes.is_none() {
            let Some(node) = find(begun.kind, begun.id, &begun.name) else {
                // Not of the tree: taken off without a word
                // (`sub_14072E5D0`, called there and by `sub_140547AD0`).
                self.begun = None;
                if let Some(world) = &mut self.world {
                    world.set_research(None);
                }
                return;
            };
            let Some(catalog) = &mut self.catalog else { return };
            begun.takes = Some(cost_and_ticks(catalog, node).1);
        }
        if begun.takes.is_some_and(|takes| begun.ticks > takes) {
            self.end_research();
        }
    }

    /// The end of a research (`sub_1406473B0`): a component is unlocked by
    /// its name; a technology is done, and what it is over is unlocked but
    /// for what is hidden. The clients do the same with event 127, and are
    /// sent nothing else.
    fn end_research(&mut self) {
        let Some(begun) = self.begun.take() else { return };
        self.info(format!("a research is done ({})", named(&begun)));
        let (kind, id, name) = (begun.kind, begun.id, begun.name);
        self.tell_everyone(&Event::RemoveLocalResearch { kind, id, name: name.clone() });
        self.tell_everyone(&Event::UnlockResearch { kind, id, name: name.clone() });
        let unlocked = match find(kind, id, &name) {
            Some(Node::Component(name, _)) => vec![name.to_ascii_lowercase()],
            Some(Node::Technology(place)) => {
                let catalog = &mut self.catalog;
                let mut seen = |name: &&&str| catalog.as_mut().is_some_and(|c| !hidden(name, definition(c, name).as_deref()));
                TREE.technologies[place].components.iter().filter(&mut seen).map(|n| n.to_ascii_lowercase()).collect()
            }
            None => Vec::new(),
        };
        if let Some(world) = &mut self.world {
            world.set_research(None);
            if let Err(e) = world.unlock((kind == TECHNOLOGY).then_some(id), &unlocked) {
                self.warn(format!("a research's end does not fit what joining players are told: {e:?}"));
            }
        }
    }
}

fn named(begun: &Begun) -> String {
    if begun.kind == TECHNOLOGY {
        format!("technology {}", begun.id)
    } else {
        String::from_utf8_lossy(&begun.name).into_owned()
    }
}

#[cfg(test)]
mod tests {
    use super::super::career::tests::{career, other};
    use super::super::tests::*;
    use super::*;
    use sw_proto::world::InventoryItem;

    /// The doors as the game's files have them, and a part of what is above
    /// them.
    const PARTS: [(&str, u32, u32, u64); 13] = [
        ("01_block", 0, 2, 0),
        ("microprocessor", 37, 100, 0),
        ("door", 13, 70, 1),
        ("hatch", 13, 50, 1),
        ("door_manual", 51, 50, 0x2001),
        ("door_manual_large", 50, 200, 0x2001),
        ("door_manual_sliding_small", 51, 40, 0x2001),
        ("door_manual_small", 50, 150, 0x2001),
        ("door_dock_large", 29, 300, 1),
        ("door_dock_small", 29, 200, 1),
        ("door_panel_straight", 28, 100, 0),
        ("large_rotor", 2, 150, 0x2000_0001),
        ("01_block_static", 0, 10, 0x2000_0838),
    ];

    /// A career with those, and `points` research points.
    fn researching(points: u32) -> (Sessions, ServerConfig) {
        let (mut s, cfg) = career(10_000, |_| {});
        s.research = points;
        let mut catalog = definitions();
        for (name, class, value, flags) in PARTS {
            catalog.insert(name, ComponentDefinition { class, value, flags, ..ComponentDefinition::default() });
        }
        s.set_definitions(catalog);
        let shown = PARTS.iter().filter(|p| p.3 & 0x2000_0880 == 0);
        let items = shown.map(|p| InventoryItem { name: p.0.as_bytes().to_vec(), flag: p.0 == "01_block" }).collect();
        let world = s.world.as_mut().unwrap();
        world.replace_or_add_recorded(Event::SetUnlockedResearch { ids: vec![] }.to_item().unwrap());
        world.replace_or_add_recorded(Event::SetInventory { items }.to_item().unwrap());
        (s, cfg)
    }

    fn begin(kind: u32, id: u32, name: &str) -> Message {
        other(70, [&kind.to_le_bytes()[..], &id.to_le_bytes(), &(name.len() as u16).to_le_bytes(), name.as_bytes()].concat())
    }

    /// The events about researches, the money and the parts a peer is sent.
    fn told(out: &[Outgoing], peer: PeerId) -> Vec<Event> {
        all_events(out, peer)
            .into_iter()
            .filter(|e| {
                matches!(
                    e,
                    Event::AddLocalResearch { .. }
                        | Event::RemoveLocalResearch { .. }
                        | Event::UnlockResearch { .. }
                        | Event::SetUnlockedResearch { .. }
                        | Event::SetInventory { .. }
                        | Event::SetCurrency { .. }
                )
            })
            .collect()
    }

    #[test]
    fn the_tree_is_the_originals() {
        assert_eq!(TREE.technologies.len(), 61);
        assert_eq!(TREE.technologies.iter().map(|t| t.components.len()).sum::<usize>() + TREE.start.len(), 709);
        let mut ids: Vec<u32> = TREE.technologies.iter().map(|t| t.id).collect();
        ids.sort_unstable();
        assert_eq!(ids, (0..61).collect::<Vec<_>>());
        // Prices the tree gives itself.
        let given: Vec<(u32, i32)> = TREE.technologies.iter().filter_map(|t| Some((t.id, t.cost?))).collect();
        assert_eq!(given, [(0, 15), (6, 15), (7, 10), (25, 20)]);
    }

    /// What the original's server answered to the same requests: 5 points
    /// for the doors, and their time.
    #[test]
    fn a_research_is_paid_for_and_there_is_one_at_a_time() {
        let (mut s, cfg) = researching(4);
        let nothing = |s: &mut Sessions, ask: Message| {
            let out = tick(s, &cfg, 2, 43, &[ask]);
            assert!(told(&out, 1).is_empty() && told(&out, 2).is_empty());
        };
        // Too few points.
        nothing(&mut s, begin(0, 5, ""));
        // Under one that is not done, a part of one, a part there is
        // already, no such technology, part or kind.
        s.research = 100;
        nothing(&mut s, begin(0, 6, ""));
        nothing(&mut s, begin(1, 0, "door_dock_small"));
        nothing(&mut s, begin(1, 0, "01_block"));
        nothing(&mut s, begin(0, 77, ""));
        nothing(&mut s, begin(1, 0, "no_such"));
        nothing(&mut s, begin(2, 5, ""));
        nothing(&mut s, other(70, vec![0; 3]));
        assert_eq!((s.money, s.research, s.begun.clone()), (10_000, 100, None));

        s.research = 5;
        let out = tick(&mut s, &cfg, 2, 43, &[begin(0, 5, "")]);
        let answer = [Event::AddLocalResearch { kind: 0, id: 5, name: vec![], ticks: 0 }, Event::SetCurrency { dword_10: 10_000, dword_14: 0 }];
        assert_eq!(told(&out, 1), answer);
        assert_eq!(told(&out, 2), answer);
        assert_eq!(s.begun.as_ref().unwrap().takes, Some(180_000));
        s.research = 100;
        nothing(&mut s, begin(0, 5, ""));
        nothing(&mut s, begin(0, 0, ""));
        assert_eq!(s.counters.unhandled_requests, 0);
    }

    /// The original, given a save with 178800 ticks of the doors: its end
    /// was events 126 and 127 and nothing else, the doors could then be
    /// spawned, what is under them not yet, and the microprocessor, never
    /// unlocked by itself, cost a point.
    #[test]
    fn a_research_unlocks_its_components_when_its_time_is_over() {
        let (mut s, cfg) = researching(7);
        s.world.as_mut().unwrap().set_research(Some(Event::AddLocalResearch { kind: 0, id: 5, name: vec![], ticks: 179_997 }.to_item().unwrap()));
        s.research_from_world();
        assert!(s.charge_spawn(&bill("door_manual")).is_none());
        for _ in 0..3 {
            let out = tick(&mut s, &cfg, 2, 43, &[]);
            assert!(told(&out, 1).is_empty());
        }
        let out = tick(&mut s, &cfg, 2, 43, &[]);
        let done = [Event::RemoveLocalResearch { kind: 0, id: 5, name: vec![] }, Event::UnlockResearch { kind: 0, id: 5, name: vec![] }];
        assert_eq!(told(&out, 1), done);
        assert_eq!(told(&out, 2), done);
        assert_eq!((s.begun.clone(), s.research), (None, 7));

        // Who joins now, and the save, have it done.
        let world = s.world().unwrap();
        assert!(world.recorded(125).is_none());
        assert_eq!(world.recorded(122), Some(&[1, 0, 5, 0, 0, 0][..]));
        let open = |name: &str| Unlocked::of(world).listed(name).unwrap();
        assert!(open("door_manual") && open("hatch") && open("01_block"));
        assert!(!open("door_dock_small") && !open("microprocessor"));
        assert_eq!(s.charge_spawn(&bill("door_manual")), Some(50));
        assert!(s.charge_spawn(&bill("door_dock_small")).is_none());

        // Now what is under it can be begun, and what stays locked by name.
        let out = tick(&mut s, &cfg, 2, 43, &[begin(0, 6, "")]);
        assert!(told(&out, 2).is_empty());
        let out = tick(&mut s, &cfg, 2, 43, &[begin(1, 0, "microprocessor")]);
        let answer = [Event::AddLocalResearch { kind: 1, id: 0, name: b"microprocessor".to_vec(), ticks: 0 }, Event::SetCurrency { dword_10: 9950, dword_14: 6 }];
        assert_eq!(told(&out, 2), answer);
        assert_eq!(s.begun.as_ref().unwrap().takes, Some(54_000));
        s.begun.as_mut().unwrap().ticks = 54_000;
        let out = tick(&mut s, &cfg, 2, 43, &[]);
        assert_eq!(told(&out, 2)[1], Event::UnlockResearch { kind: 1, id: 0, name: b"microprocessor".to_vec() });
        assert_eq!(Unlocked::of(s.world().unwrap()).listed("microprocessor"), Some(true));
    }

    /// A hidden part, which event 128 leaves out: a research by its name
    /// puts it into the list the original looks through as well
    /// (`W+769088`, `sub_1406473B0`).
    #[test]
    fn a_hidden_part_researched_by_name_is_unlocked() {
        let (mut s, cfg) = researching(100);
        s.world.as_mut().unwrap().unlock(Some(TREE.technologies[component(b"large_rotor", true).unwrap().1.unwrap()].id), &[]).unwrap();
        assert!(s.charge_spawn(&bill("large_rotor")).is_none());
        let out = tick(&mut s, &cfg, 2, 43, &[begin(1, 0, "large_rotor")]);
        assert!(matches!(told(&out, 2)[0], Event::AddLocalResearch { .. }));
        s.begun.as_mut().unwrap().ticks = s.begun.as_ref().unwrap().takes.unwrap();
        tick(&mut s, &cfg, 2, 43, &[]);
        assert_eq!((s.begun.clone(), s.world().unwrap().researched()), (None, &["large_rotor".to_string()][..]));
        assert_eq!(s.charge_spawn(&bill("large_rotor")), Some(150));
        // Not again.
        let points = s.research;
        let out = tick(&mut s, &cfg, 2, 43, &[begin(1, 0, "large_rotor")]);
        assert!(told(&out, 2).is_empty() && s.research == points);
    }

    /// One a save has that is not of the tree goes without a word
    /// (`sub_140547AD0` -> `sub_14072E5D0`), and another can be begun.
    #[test]
    fn a_research_that_is_not_in_the_tree_is_dropped() {
        for (kind, id, name) in [(0, 77, ""), (1, 0, "no_such"), (2, 5, "")] {
            let (mut s, cfg) = researching(5);
            let gone = Event::AddLocalResearch { kind, id, name: name.as_bytes().to_vec(), ticks: 9 }.to_item().unwrap();
            s.world.as_mut().unwrap().set_research(Some(gone));
            s.research_from_world();
            let out = tick(&mut s, &cfg, 2, 43, &[]);
            assert!(told(&out, 2).is_empty());
            assert_eq!((s.begun.clone(), s.world().unwrap().recorded(125)), (None, None));
            tick(&mut s, &cfg, 2, 43, &[begin(0, 5, "")]);
            assert!(s.begun.is_some());
        }
    }

    fn bill(name: &str) -> [sw_proto::NamedValue; 1] {
        [sw_proto::NamedValue { name: name.as_bytes().to_vec(), value: 1 }]
    }

    #[test]
    fn a_joining_client_and_a_save_are_given_the_research_under_way() {
        let (mut s, cfg) = researching(5);
        tick(&mut s, &cfg, 2, 43, &[begin(0, 5, "")]);
        for _ in 0..9 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        let now = |ticks| Event::AddLocalResearch { kind: 0, id: 5, name: vec![], ticks }.to_item().ok();
        let save = s.world_to_keep(None, &[]).unwrap();
        assert_eq!(save.events.iter().filter(|e| e.type_id == 125).collect::<Vec<_>>(), [&now(9).unwrap()]);
        // Before the finished ones, once.
        let world = s.world.as_mut().unwrap();
        world.set_research(now(9));
        world.set_research(now(9));
        let order: Vec<u32> = world.joining_events(&[], 1).unwrap().iter().map(|i| i.type_id).filter(|t| [122, 125, 128].contains(t)).collect();
        assert_eq!(order, [125, 122, 128]);
        // While everybody sleeps it goes on by the clock's rate.
        s.everyone_sleeps = true;
        tick(&mut s, &cfg, 2, 43, &[]);
        assert_eq!(s.begun.as_ref().unwrap().item(s.clock_went), now(10));
        tick(&mut s, &cfg, 2, 43, &[]);
        assert_eq!(s.begun.as_ref().unwrap().item(s.clock_went), now(410));
    }

    /// Without a word of what is unlocked everything is; else the parts
    /// event 128 leaves out follow the tree, and hidden ones stay locked.
    #[test]
    fn parts_the_inventory_leaves_out_follow_the_tree() {
        let (mut s, _) = researching(0);
        assert!(s.charge_spawn(&bill("large_rotor")).is_none());
        assert!(s.charge_spawn(&bill("01_block_static")).is_none());
        assert_eq!(s.charge_spawn(&bill("microprocessor")), Some(100));
        assert_eq!(s.charge_spawn(&bill("no_such")), Some(0));
    }
}
