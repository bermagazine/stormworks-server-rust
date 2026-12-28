//! What a seat has the characters do that are no players: its `ai_type`,
//! and what a gunner's or a camera operator's seat aims
//! (`crate::drive::ai`); and the oxygen a space seat gives them. Addresses are those of v1.15.33.

use super::signal::CLASS_CAMERA;
use super::{Kind, Logic};
use crate::blueprint::Blueprint;
use crate::definition::Catalog;
use crate::drive::{ai, Mount};
use crate::item::{self, Item};

/// The part a seat aims.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Aimed {
    pub body: u32,
    /// Where it is from its body's centre of mass, its own up axis the way
    /// it points.
    pub mount: Mount,
    /// Which of the vehicle's weapons it is; `None` for a camera.
    weapon: Option<u32>,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Crew {
    /// The seat's `ai_type`.
    pub kind: u32,
    pub aims: Option<Aimed>,
}

impl Logic {
    /// As the vehicle is put together (`sub_140430C50`): a seat with a
    /// custom name and `ai_type` 4 aims the last weapon part of the vehicle
    /// with the same name (`seat+5664`), one with 5 the last camera
    /// (`+5672`).
    pub(super) fn assign_crews(&mut self, plan: &Blueprint, catalog: &mut Catalog) {
        let mut crews = vec![Crew::default(); self.drive.seats.len()];
        for part in &self.parts {
            let Kind::Seat { seat } = part.kind else { continue };
            let crew = &mut crews[seat as usize];
            crew.kind = plan.drive(part.body as usize, part.component as usize).ai_type;
            if !matches!(crew.kind, ai::kind::GUNNER | ai::kind::CAMERA) {
                continue;
            }
            let name = |body: u32, component: u32| plan.bodies.get(body as usize)?.components.get(component as usize)?.custom_name.as_deref();
            let Some(mine) = name(part.body, part.component).filter(|n| !n.is_empty()) else { continue };
            crew.aims = self.parts.iter().rev().find_map(|p| {
                let component = &plan.bodies.get(p.body as usize)?.components[p.component as usize];
                let weapon = match p.kind {
                    Kind::Weapon { weapon } if crew.kind == ai::kind::GUNNER => Some(weapon),
                    _ if crew.kind == ai::kind::CAMERA && catalog.get(&component.definition).ok()?.class == CLASS_CAMERA => None,
                    _ => return None,
                };
                if name(p.body, p.component) != Some(mine) {
                    return None;
                }
                let mount = Mount::new(component.position, component.rotation, component.mirror, [0.0; 3]);
                Some(Aimed { body: p.body, mount, weapon })
            });
        }
        self.crews = crews;
    }

    /// What a seat has a character do, and what its weapon has loaded
    /// (`weapon+1000` `ammo_type`).
    pub fn crew(&self, seat: u32) -> Option<(Crew, i32)> {
        let crew = *self.crews.get(seat as usize)?;
        let weapon = crew.aims.and_then(|a| a.weapon).and_then(|w| self.weapons.list.get(w as usize));
        Some((crew, weapon.map_or(0, |w| w.loaded_type())))
    }

    /// The outfit of who sits in a seat filled for a tick from what the seat
    /// has of oxygen (0x140634760, before he breathes), as a holder fills
    /// it.
    pub fn seat_fills(&mut self, seat: u32, outfit: &mut Item) {
        let Some(s) = self.drive.seats.get_mut(seat as usize).filter(|_| item::fills_from_fluid(outfit.item)) else { return };
        let had = s.air.total;
        item::holder_fluid_charge(outfit, &mut s.air);
        if s.air.total != had {
            self.drive.fluids.stir(1.0);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::definition::{ComponentDefinition, Voxel};

    fn catalog() -> Catalog {
        let part = |class| ComponentDefinition { class, voxels: vec![Voxel { position: [0; 3], flags: 1, shape: 0 }], ..Default::default() };
        let mut catalog = Catalog::empty();
        catalog.insert("seat", part(1));
        catalog.insert("gun", ComponentDefinition { weapon_type: 2, ..part(44) });
        catalog.insert("camera", part(CLASS_CAMERA));
        catalog.insert("01_block", part(0));
        catalog
    }

    /// A vehicle of two bodies: seats on the first, what they aim on both.
    fn crews(seats: &[(u32, &str)], first: &[(&str, &str)], second: &[(&str, &str)]) -> Vec<Crew> {
        let component = |x: usize, part: &str, more: &str| format!("<c d=\"{part}\"><o r=\"1,0,0,0,1,0,0,0,1\" {more}><vp x=\"{x}\" y=\"0\" z=\"0\"/></o></c>");
        let named = |list: &[(&str, &str)], from: usize| -> String { list.iter().enumerate().map(|(i, (part, name))| component(from + i, part, &format!("custom_name=\"{name}\""))).collect() };
        let chairs: String = seats.iter().enumerate().map(|(i, (kind, name))| component(i, "seat", &format!("ai_type=\"{kind}\" custom_name=\"{name}\""))).collect();
        let text = format!(
            "<vehicle><bodies><body><components>{chairs}{}</components></body><body><components>{}</components></body></bodies></vehicle>",
            named(first, seats.len()),
            named(second, 20)
        );
        let logic = Logic::of(&Blueprint::parse(&text).unwrap(), &mut catalog());
        (0..seats.len() as u32).map(|seat| logic.crew(seat).unwrap().0).collect()
    }

    #[test]
    fn a_gunner_aims_the_last_gun_of_its_name_and_a_camera_operator_the_camera() {
        let guns = [("gun", "Gunner 1"), ("camera", "Gunner 1"), ("gun", "Gunner 1"), ("gun", "Pilot")];
        let crew = crews(&[(4, "Gunner 1"), (5, "Gunner 1"), (4, "Gunner 2"), (3, "Pilot"), (4, "")], &guns, &[("gun", "Gunner 2"), ("gun", "")]);
        assert_eq!(crew.iter().map(|c| c.kind).collect::<Vec<_>>(), [4, 5, 4, 3, 4]);
        let aimed = |i: usize| crew[i].aims.map(|a| (a.body, a.weapon));
        assert_eq!(aimed(0), Some((0, Some(1))));
        assert_eq!(aimed(1), Some((0, None)));
        assert_eq!(aimed(2), Some((1, Some(3))));
        // A pilot's guns are his own, and a seat without a name has none.
        assert_eq!((aimed(3), aimed(4)), (None, None));
    }

    /// Two seats on one network of oxygen: each takes a thousandth of a unit,
    /// and fills a space suit by a hundredth a tick, not a torch.
    #[test]
    fn a_seat_fills_the_suit_of_who_sits_in_it() {
        use crate::definition::{LogicNode, Surface};
        use crate::fluid::OXYGEN;
        let mut catalog = catalog();
        for (name, orientation) in [("left", 0), ("right", 1)] {
            let nodes = vec![LogicNode { is_output: false, kind: 3, position: [0; 3] }];
            let surfaces = vec![Surface { position: [0; 3], orientation, rotation: 0, shape: 3, trans_type: 2 }];
            catalog.insert(name, ComponentDefinition { class: 1, voxels: vec![Voxel { position: [0; 3], flags: 1, shape: 0 }], nodes, node_orientations: vec![orientation], surfaces, ..Default::default() });
        }
        let parts: String = ["left", "right"].iter().enumerate().map(|(x, part)| format!("<c d=\"{part}\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" y=\"0\" z=\"0\"/></o></c>")).collect();
        let plan = Blueprint::parse(&format!("<vehicle><bodies><body><components>{parts}</components></body></bodies></vehicle>")).unwrap();
        let mut logic = Logic::of(&plan, &mut catalog);
        assert_eq!(logic.drive().fluids.islands.len(), 1);
        let network = &mut logic.drive_mut().fluids.islands[0];
        (network.vol[OXYGEN], network.total) = (3.6, 3.6);
        for _ in 0..20 {
            logic.tick();
        }
        let had = |logic: &Logic, seat: usize| logic.drive().seats[seat].air.vol[OXYGEN];
        assert!((had(&logic, 0) - 0.001).abs() < 1e-4 && (had(&logic, 1) - 0.001).abs() < 1e-4, "{} {}", had(&logic, 0), had(&logic, 1));
        let worn = |item| Item { oxygen: 50.0, ..Item::new(item, [255; 4]) };
        let (mut suit, mut torch) = (worn(79), worn(15));
        let before = had(&logic, 0);
        logic.seat_fills(0, &mut suit);
        logic.seat_fills(0, &mut torch);
        assert!((suit.oxygen - 50.01).abs() < 1e-5 && torch.oxygen == 50.0, "{} {}", suit.oxygen, torch.oxygen);
        assert!((before - had(&logic, 0) - 0.01 / 60.0).abs() < 1e-7);
        for _ in 0..600 {
            logic.seat_fills(0, &mut suit);
            logic.tick();
        }
        let network = logic.drive().fluids.islands[0].vol[OXYGEN];
        assert!((suit.oxygen - 56.01).abs() < 0.01, "{}", suit.oxygen);
        assert!((network + had(&logic, 0) + had(&logic, 1) + (suit.oxygen - 50.0) / 60.0 - 3.6).abs() < 1e-3, "{network}");
        // It has had a while without taking any: nothing is worked out.
        for _ in 0..60 {
            logic.tick();
        }
        assert!(logic.drive().fluids.at_rest());
    }

    /// The gunners of the game's own armed ships and aircraft, with
    /// `SW_GAME_ROM` at the game's `rom` folder.
    #[test]
    fn the_games_gunners_have_their_guns() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let data = std::path::Path::new(&rom).join("data");
        for (file, wanted) in [("vehicle_67", vec![(1, None), (4, Some(2)), (4, Some(4))]), ("vehicle_401", vec![(1, None), (4, Some(2)), (4, Some(4)), (5, Some(1))]), ("vehicle_80", vec![(4, Some(1))])] {
            let text = std::fs::read(data.join("missions/dlc_weapons_ai").join(file).with_extension("xml")).unwrap();
            let logic = Logic::of(&Blueprint::parse(&String::from_utf8_lossy(&text)).unwrap(), &mut Catalog::new(data.join("definitions")));
            let mut found: Vec<_> = (0..).map_while(|seat| logic.crew(seat)).map(|(c, _)| (c.kind, c.aims.map(|a| a.body))).filter(|c| c.0 != 0).collect();
            found.sort();
            let mut wanted = wanted;
            wanted.sort();
            assert_eq!(found, wanted, "{file}");
        }
    }
}
