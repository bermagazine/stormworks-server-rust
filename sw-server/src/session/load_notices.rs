//! What everybody is told when a vehicle that is too large or too heavy for
//! the game is loaded (`sub_14053D0D0`, called for each vehicle a load puts
//! into the world, a streamed one each time, before event 43): HUD
//! notifications, event 123, to every player in the game (`sub_14053CF80`).
//! Measured on the original v1.15.33 (2026-12-28): the limits of size,
//! shapes, lights and monitors, their order, and nothing for a structure.
//!
//! Not told: "Buoyancy Generation Failed" (`body+4128`, set at
//! `sub_1403EC5A0` 0x1403EF32C when an opening's outline is not closed
//! after 1,000,000 steps): this server's hull generator does not walk the
//! outlines that way.

use crate::vehicle::Definition;
use sw_proto::Event;

/// The kinds of notification used: a red one and a yellow one.
const BAD: u32 = 10;
const SLOW: u32 = 7;

/// The collision shapes of its bodies (`*(body+1728)+344`): one for each
/// region of the body's voxels that has a shape (`sub_14040DA70`). The
/// boxes seats and the like add of their own are not counted there.
fn shapes(definition: &Definition) -> usize {
    match (&definition.assembly, &definition.hull) {
        (Some(assembly), _) => assembly.pieces.iter().map(|p| p.hull.regions.len()).sum(),
        (None, Some(hull)) => hull.regions.len(),
        (None, None) => 0,
    }
}

/// Its extent in metres (`L+740`..`L+760`, `sub_140420BF0`): from the lowest
/// voxel to the highest, so a voxel less than its size. The first body's
/// box, all zeros when it has no voxel, grown by the others'.
fn extent(definition: &Definition) -> [f32; 3] {
    let mut boxes = definition.body_boxes.iter();
    let (mut lo, mut hi) = boxes.next().copied().flatten().unwrap_or_default();
    for (l, h) in boxes.flatten() {
        for i in 0..3 {
            lo[i] = lo[i].min(l[i]);
            hi[i] = hi[i].max(h[i]);
        }
    }
    [0, 1, 2].map(|i| (hi[i] - lo[i]) as f32 * 0.25)
}

/// The notifications for a vehicle that was loaded, in their order. None
/// for a structure: one whose document was fixed in place (`G+192`,
/// `L+672`).
pub(super) fn load_notices(definition: &Definition) -> Vec<Event> {
    let mut notices = Vec::new();
    if definition.structure {
        return notices;
    }
    let mut warn = |text: &str, kind| notices.push(Event::AddHudNotification { title: b"WARNING".to_vec(), text: text.as_bytes().to_vec(), kind });
    // The sizes of the three largest workbenches.
    let [x, y, z] = extent(definition);
    let fits = (x < 37.5 && y < 11.0 && z < 36.0) || (x < 23.5 && y < 21.5 && z < 58.25) || (x < 23.5 && y < 58.25 && z < 23.5);
    if !fits {
        warn("A vehicle has loaded that was created in a modified version of the game. This is not supported and may cause low framerate.", BAD);
    }
    let counts = [
        (definition.bodies.len(), 0x32, "physics bodies"),
        (shapes(definition), 0x7D0, "physics shapes"),
        (definition.lights as usize, 0x32, "lights"),
        (definition.monitors as usize, 0x1E, "monitors"),
    ];
    for (count, most, what) in counts {
        if count > most {
            warn(&format!("Performance Warning: A vehicle has loaded that contains a large number of {what}."), SLOW);
        }
    }
    // The length of its document's text (`L+684`).
    if definition.text_len > 0xE0_0000 {
        warn("A vehicle has loaded with a large file size (>14MB) and may impact performance or fail to load correctly.", BAD);
    } else if definition.text_len > 0xA0_0000 {
        warn("A vehicle has loaded with a large file size (>10MB) and may impact performance.", SLOW);
    }
    notices
}

/// What everybody is told when the stock of a workbench's tile did not have
/// what a vehicle is filled with at its first spawn (`sub_140538AF0`,
/// 0x140538AF0 .., strings 2382, 2384, 2383, 2386 and 2490, in this order).
/// Of jet fuel it says diesel too: its own string, 2385, is not used.
pub(super) fn fill_notices(short: crate::world::Short) -> Vec<Event> {
    let said = [
        (short.fuel, "Missing required diesel to fill tanks to requested level"),
        (short.coal, "Missing required coal to fill ducts/hopper to requested level"),
        (short.uranium, "Missing required uranium ingots to fill fuel rods to requested level"),
        (short.solid, "Missing required solid propellant to fuel solid rockets to requested level"),
    ];
    said.into_iter()
        .filter(|(short, _)| *short)
        .map(|(_, text)| Event::AddHudNotification { title: b"WARNING".to_vec(), text: text.as_bytes().to_vec(), kind: SLOW })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn told(definition: &Definition) -> Vec<(String, u32)> {
        load_notices(definition)
            .into_iter()
            .map(|e| match e {
                Event::AddHudNotification { title, text, kind } => {
                    assert_eq!(title, b"WARNING");
                    (String::from_utf8(text).unwrap(), kind)
                }
                other => panic!("{other:?}"),
            })
            .collect()
    }

    fn small() -> Definition {
        Definition::parse(crate::vehicle::tests::SMALL, None).unwrap()
    }

    /// The vehicles the original was given, and what it told its client of
    /// each.
    #[test]
    fn the_original_said_the_same_of_these() {
        use sw_core::definition::{Catalog, ComponentDefinition, Voxel};
        let mut catalog = Catalog::empty();
        for (name, class) in [("01_block", 0), ("small_light", 10), ("monitor_1", 43)] {
            let voxels = vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
            catalog.insert(name, ComponentDefinition { class, mass: 1.0, voxels, ..Default::default() });
        }
        let row = |name: &str, count: i32, y: i32| -> String {
            (0..count).map(|x| format!("<c d=\"{name}\"><o r=\"1,0,0,0,1,0,0,0,1\" sc=\"6\"><vp x=\"{x}\" y=\"{y}\"/></o></c>")).collect()
        };
        // Blocks that do not touch: each a shape of its own.
        let apart = |count: i32| -> String {
            (0..count)
                .map(|n| format!("<c d=\"01_block\"><o r=\"1,0,0,0,1,0,0,0,1\" sc=\"6\"><vp x=\"{}\" y=\"{}\" z=\"{}\"/></o></c>", n / 169 * 2, n / 13 % 13 * 2, n % 13 * 2))
                .collect()
        };
        let mut said = |components: String, more: &str| {
            let text = format!(
                "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<vehicle data_version=\"3\" bodies_id=\"2\"{more}><authors/><bodies><body unique_id=\"1\">\
                 <components>{components}</components></body></bodies><logic_node_links/></vehicle>"
            );
            let words = |(text, kind): (String, u32)| (text.trim_end_matches('.').rsplit(' ').next().unwrap().to_owned(), kind);
            told(&Definition::parse(&text, Some(&mut catalog)).unwrap()).into_iter().map(words).collect::<Vec<_>>()
        };
        let one = |word: &str, kind| vec![(word.to_owned(), kind)];
        assert_eq!(said(row("small_light", 51, 0), ""), one("lights", 7));
        assert_eq!(said(row("small_light", 50, 0), ""), []);
        assert_eq!(said(row("01_block", 151, 0), ""), one("framerate", 10));
        assert_eq!(said(row("01_block", 150, 0), ""), []);
        assert_eq!(said(apart(2001), ""), one("shapes", 7));
        assert_eq!(said(apart(2000), ""), []);
        assert_eq!(said(row("monitor_1", 31, 0), ""), one("monitors", 7));
        assert_eq!(said(row("monitor_1", 30, 0), ""), []);
        assert_eq!(said(row("small_light", 51, 0), " is_static=\"true\""), []);
        assert_eq!(said(row("01_block", 151, 0) + &row("small_light", 51, 1), ""), [one("framerate", 10), one("lights", 7)].concat());
    }

    #[test]
    fn a_vehicle_past_the_limits_is_warned_of_when_it_loads() {
        let mut d = small();
        assert_eq!(told(&d), []);
        // At the limits nothing is said; past them, in the original's order.
        d.bodies = vec![d.bodies[0]; 50];
        (d.lights, d.monitors, d.text_len) = (50, 30, 0xA0_0000);
        assert_eq!(told(&d), []);
        d.bodies.push(d.bodies[0]);
        (d.lights, d.monitors, d.text_len) = (51, 31, 0xA0_0001);
        let count = |what: &str| (format!("Performance Warning: A vehicle has loaded that contains a large number of {what}."), 7);
        let file = "A vehicle has loaded with a large file size (>10MB) and may impact performance.".to_owned();
        assert_eq!(told(&d), [count("physics bodies"), count("lights"), count("monitors"), (file, 7)]);
        d.text_len = 0xE0_0001;
        let file = "A vehicle has loaded with a large file size (>14MB) and may impact performance or fail to load correctly.".to_owned();
        assert_eq!(told(&d).last(), Some(&(file, 10)));
        // A structure of the map is none of it; one only its addon's
        // component fixes in place is no structure.
        d.is_static = true;
        assert_eq!(told(&d).len(), 4);
        d.structure = true;
        assert_eq!(told(&d), []);
    }

    /// `sub_140538AF0`, 0x140538AF0 ..: one for each kind, diesel first.
    #[test]
    fn a_stock_that_is_short_is_told_by_its_kinds() {
        use crate::world::Short;
        let said = |short: Short| {
            let word = |e: Event| match e {
                Event::AddHudNotification { title, text, kind: 7 } if title == b"WARNING" => String::from_utf8(text).unwrap().split(' ').nth(2).unwrap().to_owned(),
                other => panic!("{other:?}"),
            };
            fill_notices(short).into_iter().map(word).collect::<Vec<_>>()
        };
        assert!(said(Short::default()).is_empty());
        assert_eq!(said(Short { fuel: true, coal: true, uranium: true, solid: true }), ["diesel", "coal", "uranium", "solid"]);
        assert_eq!(said(Short { uranium: true, ..Short::default() }), ["uranium"]);
    }

    #[test]
    fn a_vehicle_larger_than_every_workbench_is_from_a_modified_game() {
        let mut d = small();
        // 37.25 m, 10.75 m and 35.75 m from the first voxel to the last.
        d.body_boxes = vec![Some(([0; 3], [149, 43, 143]))];
        assert_eq!(told(&d), []);
        let modified = ("A vehicle has loaded that was created in a modified version of the game. This is not supported and may cause low framerate.".to_owned(), 10);
        // Two bodies are one box; 37.5 m is too much.
        d.body_boxes = vec![Some(([0; 3], [149, 43, 143])), None, Some(([-1, 0, 0], [0, 0, 0]))];
        assert_eq!(told(&d), [modified.clone()]);
        // The long and the high workbench.
        d.body_boxes = vec![Some(([0; 3], [93, 85, 232]))];
        assert_eq!(told(&d), []);
        d.body_boxes = vec![Some(([0; 3], [93, 232, 93]))];
        assert_eq!(told(&d), []);
        d.body_boxes = vec![Some(([0; 3], [93, 232, 94]))];
        assert_eq!(told(&d), [modified.clone()]);
        // A first body without a voxel counts as one at the origin.
        d.body_boxes = vec![None, Some(([200, 0, 0], [210, 0, 0]))];
        assert_eq!(told(&d), [modified]);
    }
}
