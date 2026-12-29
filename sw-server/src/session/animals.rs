//! What the animals of the sea near a player are up to, on the host
//! (`sw_core::animal`, `physics::animals`): whom they go for, what they do
//! to them, and what the players are told. Addresses are those of
//! v1.15.33.
//!
//! The scene's tick asks each of them after its body's tick
//! (`sub_140613750`): event 108 `set_shark_state` when it means something
//! else than before, with its way and its goal, and what event 80 says
//! again now and then (where it is, `session::object_motion`); event 109
//! `set_animal_dragging` when it takes hold of somebody and when it lets
//! go.

use std::cell::OnceCell;

use super::*;
use crate::physics::Struck;
use sw_core::animal::{Deed, Kind, Prey, Sea};
use sw_core::ground::sea_floor;
use sw_proto::damage::{SpawnEmp, VehicleContact};
use sw_proto::object::SceneAttachment;

/// `entity+1780` of a character an animal has caught: -20 a tick
/// (0x140647850).
const JAWS: f32 = -1200.0;

/// Event 108 `set_shark_state` (`sub_14062B550`).
fn set_shark_state(id: u32, animal: &sw_core::animal::Animal) -> PoolItem {
    let mut body = Vec::with_capacity(44);
    body.extend(id.to_le_bytes());
    for v in animal.heading {
        body.extend(v.to_le_bytes());
    }
    for v in animal.goal {
        body.extend(v.to_le_bytes());
    }
    body.extend(animal.state.to_le_bytes());
    PoolItem { type_id: 108, body }
}

/// Event 109 `set_animal_dragging` (`sub_1401B0F60`).
pub(super) fn set_animal_dragging(id: u32, other: u32, on: bool) -> PoolItem {
    let mut body = Vec::with_capacity(9);
    body.extend(id.to_le_bytes());
    body.extend(other.to_le_bytes());
    body.push(u8::from(on));
    PoolItem { type_id: 109, body }
}

/// Whom and what there is to hunt: the same for all of them in a tick, made
/// when the first asks.
#[derive(Default)]
struct Game {
    people: OnceCell<Vec<Prey>>,
    ships: OnceCell<Vec<Prey>>,
}

/// The world as an animal's mind sees it.
struct Waters<'a> {
    s: &'a Sessions,
    game: &'a Game,
    seed: u32,
    islands: &'a [sea_floor::Island],
}

impl Waters<'_> {
    fn prey_of(&self, object: &Object) -> Option<Prey> {
        let id = object.id as u32;
        match &object.body {
            Body::Character { vitals, .. } => {
                let (wet, carried) = self.s.physics.as_ref()?.wetness(id)?;
                Some(Prey { id, at: object.position(), wet, creature: false, alive: true, held: carried || vitals.attach.animal.is_attached })
            }
            // Type 72: `+3516` in the water, whoever carries it.
            Body::Creature { vitals, .. } => {
                let wet = self.s.physics.as_ref()?.creatures.of(id)?.creature.wet;
                Some(Prey { id, at: object.position(), wet, creature: true, alive: vitals.health > 0.0, held: false })
            }
            _ => None,
        }
    }

    fn vehicle(&self, vehicle: &crate::vehicle::Vehicle) -> Option<Prey> {
        Some(Prey { id: vehicle.id, at: vehicle.transform.pos, wet: 1.0, creature: false, alive: true, held: false })
    }
}

impl Sea for Waters<'_> {
    fn rand(&mut self) -> i32 {
        self.seed = self.seed.wrapping_mul(214_013).wrapping_add(2_531_011);
        ((self.seed >> 16) & 0x7FFF) as i32
    }

    fn floor(&self, x: f64, z: f64) -> f32 {
        sea_floor::height_at(self.islands, x, z)
    }

    fn island(&self, at: [f64; 3]) -> Option<[f64; 3]> {
        let [x, z] = [at[0], at[2]].map(|v| (v * 0.001 + 0.5).floor());
        self.islands.iter().any(|i| f64::from(i.0) == x && f64::from(i.1) == z).then_some([x * 1000.0, 0.0, z * 1000.0])
    }

    fn open_sea(&self, at: [f64; 3]) -> Option<[f64; 2]> {
        // Of the tiles without a file the nearest within 10 km, the first of
        // those as near in the order of x, then z (`sub_1404D6F00`). Only
        // those the world has a record of: a tile of the open sea gets one
        // when it is first wanted for a player (`sub_1404D60C0`).
        let here = [at[0], at[2]].map(|v| (v * 0.001 + 0.5).floor() as i32);
        let near = |v: i32, k: usize| (here[k].saturating_sub(10)..=here[k].saturating_add(10)).contains(&v) && (-128..128).contains(&v);
        let tiles = self.s.world.as_ref()?.tiles().into_iter().filter(|(x, z, name)| name.is_empty() && near(*x, 0) && near(*z, 1));
        let far = |(x, z): (i32, i32)| {
            let d = [at[0] - f64::from(x as f32 * 1000.0), at[2] - f64::from(z as f32 * 1000.0)].map(|v| v as f32);
            d[1] * d[1] + d[0] * d[0]
        };
        let best = tiles.map(|(x, z, _)| (far((x, z)), x, z)).min_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        best.map(|(_, x, z)| [f64::from(x) * 1000.0, f64::from(z) * 1000.0])
    }

    fn sharks(&self) -> bool {
        self.s.world.as_ref().and_then(World::settings).is_some_and(|s| s.sharks)
    }

    fn megalodon(&self) -> bool {
        self.s.world.as_ref().and_then(World::settings).is_some_and(|s| s.megalodon)
    }

    fn people(&self) -> &[Prey] {
        self.game.people.get_or_init(|| {
            let players = self.s.peers.iter().filter(|p| p.state == PeerState::Loaded).filter_map(|p| p.character.as_ref());
            let mut people: Vec<Prey> = players.chain(&self.s.loose).filter_map(|o| self.prey_of(o)).collect();
            people.sort_by_key(|p| p.id);
            people
        })
    }

    fn person(&self, id: u32) -> Option<Prey> {
        self.prey_of(self.s.loaded_object(id)?)
    }

    fn ships(&self) -> &[Prey] {
        self.game.ships.get_or_init(|| {
            let Some(world) = &self.s.world else { return Vec::new() };
            let heavy = |v: &&crate::vehicle::Vehicle| v.logic.is_some() && !v.definition.is_static && v.definition.mass >= 10_000.0;
            world.spawned().iter().filter(heavy).filter_map(|v| self.vehicle(v)).filter(|p| p.at[1] < 10.0).collect()
        })
    }

    fn ship(&self, id: u32) -> Option<Prey> {
        let world = self.s.world.as_ref()?;
        world.spawned().iter().find(|v| v.id == id && v.logic.is_some()).and_then(|v| self.vehicle(v))
    }

    fn hull_between(&self, from: [f64; 3], to: [f64; 3]) -> Option<(u32, u32)> {
        match self.s.physics.as_ref()?.first_struck(from, to)? {
            Struck::Vehicle(vehicle, body) => Some((vehicle, body)),
            _ => None,
        }
    }

    fn whom_between(&self, from: [f64; 3], to: [f64; 3], not: u32) -> Option<u32> {
        let met = self.s.physics.as_ref()?.all_struck(from, to);
        match met.into_iter().find(|m| *m != Struck::Living(not))? {
            Struck::Living(id) => Some(id),
            _ => None,
        }
    }
}

impl Sessions {
    /// What comes with a tile each time it is activated (`sub_1404D0840`,
    /// the end of its stage 2): with the setting `sharks` one to four of
    /// them in one of 150 tiles that are no island, and beyond the 64th row
    /// as many whales in one of 8; with `megalodon` one in a thousand has
    /// one, and one in 200 whose floor is 150 m down a kraken. The space
    /// world's tiles are asked as well. They wait where the streamer finds
    /// them.
    pub(super) fn sea_life(&mut self, tiles: &[(i32, i32)]) {
        let Some((sharks, megalodon)) = self.world.as_ref().and_then(World::settings).map(|s| (s.sharks, s.megalodon)) else { return };
        if tiles.is_empty() || !sharks && !megalodon {
            return;
        }
        let islands = std::mem::take(&mut self.sea_islands).or_else(|| self.world.as_ref()?.sea_floor_islands()).unwrap_or_default();
        let mut seed = self.host_seed;
        let mut rand = || {
            seed = seed.wrapping_mul(214_013).wrapping_add(2_531_011);
            ((seed >> 16) & 0x7FFF) as i32
        };
        let part = |r: i32, by: f32| r as f32 / 32767.0 * by;
        let mut come: Vec<([f64; 3], u32, f32)> = Vec::new();
        for &(x, y) in tiles {
            let island = islands.iter().any(|i| (i.0, i.1) == (x, y));
            let middle = [x, y].map(|v| v as f32 * 1000.0);
            // Somewhere on the tile: along z first.
            let there = |depth: f64, rand: &mut dyn FnMut() -> i32| {
                let z = part(rand(), 1000.0) - 500.0;
                let x = part(rand(), 1000.0) - 500.0;
                [f64::from(x) + f64::from(middle[0]), depth, f64::from(z) + f64::from(middle[1])]
            };
            if sharks {
                if !island && rand() % 150 == 0 {
                    for _ in 0..rand() % 4 + 1 {
                        let at = there(-10.0, &mut rand);
                        come.push((at, 0, part(rand(), 1.5) + 0.5));
                    }
                }
                let (mut none, mut whales) = (rand() % 12, 0);
                if !island && y > 64 {
                    none = rand() % 8;
                    whales = rand() % 4 + 1;
                }
                for _ in 0..if none == 0 { whales } else { 0 } {
                    let at = there(-50.0, &mut rand);
                    come.push((at, 1, part(rand(), 1.5) + 0.5));
                }
            }
            if megalodon {
                if !island && rand() % 1000 == 0 {
                    // Its place alone is a sum of `f32`.
                    let [x, y, z] = there(-50.0, &mut rand);
                    come.push(([f64::from(x as f32), y, f64::from(z as f32)], 0, 11.0));
                }
                if rand() % 200 == 0 && sea_floor::height_at(&islands, f64::from(middle[0]), f64::from(middle[1])) < -150.0 {
                    come.push((there(-100.0, &mut rand), 4, 1.0));
                }
            }
        }
        self.host_seed = seed;
        self.sea_islands = Some(islands);
        for (at, kind, scale) in come {
            let mut place = [0.0; 16];
            (place[0], place[5], place[10], place[15]) = (1.0, 1.0, 1.0, 1.0);
            place[12..15].copy_from_slice(&at);
            if let Some(object) = self.new_animal(place, kind, scale) {
                self.add_away(object);
            }
        }
    }

    /// The animals' minds, after their bodies' ticks.
    pub(super) fn animal_pass(&mut self) {
        let Some(physics) = self.physics.as_mut().filter(|p| !p.animals.is_empty()) else { return };
        // A copy, so that the jaws still know whose body is whose.
        let mut animals = physics.animals.clone();
        let islands = std::mem::take(&mut self.sea_islands).or_else(|| self.world.as_ref()?.sea_floor_islands()).unwrap_or_default();
        let mut told = Vec::new();
        let mut done: Vec<(u32, Deed)> = Vec::new();
        let game = Game::default();
        for beast in animals.iter_mut() {
            let Some(frame) = self.physics.as_ref().and_then(|p| p.animal_frame(beast.body)) else { continue };
            let head = beast.limbs.get(sw_core::animal::kraken::HEAD).and_then(|b| self.physics.as_ref()?.animal_frame(*b));
            let mut deeds = Vec::new();
            let mut waters = Waters { s: self, game: &game, seed: self.host_seed, islands: &islands };
            let tell = beast.animal.think(beast.id, &frame, head.as_ref(), &mut waters, &mut deeds);
            self.host_seed = waters.seed;
            if tell {
                told.push(set_shark_state(beast.id, &beast.animal));
            }
            done.extend(deeds.into_iter().map(|d| (beast.id, d)));
        }
        self.sea_islands = Some(islands);
        if let Some(physics) = self.physics.as_mut() {
            physics.animals = animals;
        }
        for (id, deed) in done {
            self.animal_does(id, deed);
        }
        for event in told {
            self.tell_everyone_item(&event);
        }
    }

    fn animal_does(&mut self, id: u32, deed: Deed) {
        match deed {
            Deed::Seize(other) => {
                self.tell_everyone_item(&set_animal_dragging(id, other, true));
                self.animal_seizes(id, other);
            }
            Deed::LetGo => {
                self.tell_everyone_item(&set_animal_dragging(id, 0, false));
                self.animal_lets_go(id);
            }
            Deed::Bite(other) => {
                self.tell_everyone_item(&weapons::damage_character(other, 50.0, false, false, [0.0; 3]));
                self.struck(other, 50.0);
            }
            Deed::Stun(position) => {
                let (ticks, inner, outer) = (30, 100.0, 300.0);
                self.tell_everyone_item(&SpawnEmp { position, ticks, inner, outer }.to_item());
                self.emp_own_copy(position, ticks, inner, outer);
            }
            Deed::Cry(sound) => {
                let Some(at) = self.physics.as_ref().and_then(|p| p.animal_transform(id)) else { return };
                let mut body: Vec<u8> = sound.to_le_bytes().to_vec();
                body.extend(at[12..15].iter().flat_map(|v| v.to_le_bytes()));
                body.extend([50.0f32, 500.0, 1.0, 0.5, 1.0].iter().flat_map(|v| v.to_le_bytes()));
                self.tell_everyone_item(&PoolItem { type_id: 162, body });
            }
            Deed::Ram { vehicle, body, at, amount } => {
                if !self.world.as_ref().and_then(World::settings).is_some_and(|s| s.vehicle_damage) {
                    return;
                }
                let centre = self.world.as_ref().and_then(|w| w.spawned().iter().find(|v| v.id == vehicle)?.definition.centres.get(body as usize).copied());
                let position = centre.and_then(|c| self.physics.as_ref()?.body_local(vehicle, body, c, at));
                if let Some(position) = position {
                    self.contact_vehicle(VehicleContact {
                        kind: sw_core::damage::CONTACT_DAMAGES,
                        vehicle_id: vehicle,
                        body,
                        position,
                        normal: [0.0; 3],
                        amount,
                        flag: false,
                        radius: 4.0,
                    });
                }
            }
        }
    }

    /// Event 109 with its flag on, on the host's own copies
    /// (`sub_140647850`): the character's object says who has it, an NPC
    /// is a ragdoll from there on, held by its spine at the jaws
    /// (`sub_1404A4650`); a vehicle hangs on the animal by its heaviest
    /// body (`sub_1404A4910`).
    fn animal_seizes(&mut self, id: u32, other: u32) {
        let Some(takes_ships) = self.physics.as_ref().and_then(|p| p.animals.of(id)).map(|a| a.animal.takes_ships()) else { return };
        if takes_ships {
            let Some(vehicle) = self.world.as_ref().and_then(|w| w.spawned().iter().find(|v| v.id == other)) else { return };
            if let Some(physics) = self.physics.as_mut() {
                physics.tie_animal_to_vehicle(id, vehicle);
            }
            return;
        }
        if self.any_character(other).is_none() {
            return;
        }
        if let Some(harm) = self.physics.as_mut().and_then(|p| p.npc_harm(other)) {
            harm.other = JAWS;
        }
        self.animal_ties(id, other);
    }

    /// `sub_1404A4650`: the character lets go of all, whoever had it too;
    /// then it is this one's.
    pub(super) fn animal_ties(&mut self, id: u32, other: u32) {
        self.let_go_of_all(other);
        self.animal_lets_go(id);
        if self.npc_object(other).is_some() {
            self.npc_falls(other);
        }
        if let Some(Body::Character { vitals, .. }) = self.any_character(other).map(|o| &mut o.body) {
            vitals.attach.animal = SceneAttachment { scene_object_id: id as i32, is_attached: true };
        }
        if let Some(physics) = self.physics.as_mut() {
            physics.tie_animal_to_character(id, other);
        }
    }

    /// Its jaws open (`sub_1404A4860`, `sub_14044E2D0`): an NPC that lives
    /// swims again.
    pub(super) fn animal_lets_go(&mut self, id: u32) {
        let Some(held) = self.physics.as_mut().and_then(|p| p.untie_animal(id)) else { return };
        let mut lives = false;
        if let Some(Body::Character { vitals, .. }) = self.any_character(held).map(|o| &mut o.body) {
            vitals.attach.animal = SceneAttachment::default();
            lives = vitals.health > 0.0;
        }
        if lives {
            if let Some(physics) = self.physics.as_mut() {
                physics.npc_revived(held);
            }
        }
    }

    /// Event 102 on the host's own copy of a living thing that is no
    /// character (`sub_14064D5A0`): an animal's health is taken at once,
    /// whatever the settings say, and a shark or whale smaller than a
    /// megalodon flees for three seconds. An animal's is asked to be told
    /// ([`Sessions::health_told`]).
    pub(super) fn struck(&mut self, id: u32, amount: f32) {
        let Some(at) = self.loose_at.find(&self.loose, id) else { return };
        let object = &mut self.loose[at];
        if matches!(object.body, Body::Creature { .. }) {
            // A creature's comes off with the next tick of its health.
            if let Some(c) = self.physics.as_mut().and_then(|p| p.creatures.of_mut(id)) {
                c.creature.harm.blow -= amount;
            } else if let Body::Creature { vitals, .. } = &mut object.body {
                vitals.health = (vitals.health - amount).max(0.0);
            }
            return;
        }
        let Body::Animal { vitals, .. } = &mut object.body else { return };
        if vitals.health <= 0.0 {
            return;
        }
        vitals.health = (vitals.health - amount).max(0.0);
        self.health_echoes.push(super::volcano::HealthEcho::new(id, vitals.health));
        let alive = vitals.health > 0.0;
        if let Some(a) = self.physics.as_mut().and_then(|p| p.animals.of_mut(id)) {
            a.animal.alive = alive;
            if a.animal.kind == Kind::Kraken {
                a.animal.arms.anger += amount * amount / 200.0;
                a.animal.arms.dies = !alive;
            }
            if a.animal.kind == Kind::Shark && a.animal.scale <= 10.0 {
                (a.animal.state, a.animal.timer) = (sw_core::animal::state::FLEE, 180);
            }
        }
    }

    /// Event 100 on the host's own copy (`sub_14064D070`): the health alone.
    /// A creature's next tick makes it dead, an animal swims on.
    pub(super) fn animal_killed(&mut self, id: u32) {
        let Some(Body::Animal { vitals, .. } | Body::Creature { vitals, .. }) = self.loose_mut(id).map(|o| &mut o.body) else { return };
        vitals.health = 0.0;
    }

    /// Event 86 on the host's own copy (`sub_140606F50`): its body is
    /// where the object was put.
    pub(super) fn animal_put(&mut self, id: u32) {
        let Some(at) = self.loose_ref(id).filter(|o| matches!(o.body, Body::Animal { .. })).map(|o| o.transform) else { return };
        if let Some(physics) = self.physics.as_mut() {
            physics.put_animal(id, &at);
        }
    }

    /// The animals' objects are where their bodies went.
    pub(super) fn animals_moved(&mut self) {
        let Some(physics) = self.physics.as_ref().filter(|p| !p.animals.is_empty()) else { return };
        for object in self.loose.iter_mut().filter(|o| matches!(o.body, Body::Animal { .. })) {
            if let Some(transform) = physics.animal_transform(object.id as u32) {
                object.transform = transform;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::lab::Lab;
    use super::*;
    use sw_core::space::{with_backend, Backend};

    fn word(item: &PoolItem, at: usize) -> u32 {
        u32::from_le_bytes(item.body[at..at + 4].try_into().unwrap())
    }

    /// A shark and a whale beside the island's sea: they swim, the player
    /// hears of their minds (108, and 80 with its 40 bytes), never of their
    /// places. The original server v1.15.33 told the same two events of the
    /// same animals. The struck shark flees, the killed one is dead.
    #[test]
    fn animals_swim_and_are_told_by_their_minds() {
        with_backend(Backend::Bullet, || {
            let script = "function act(t) if t == 0 then\n\
                who.shark = server.spawnAnimal(matrix.translation(1000, -20, 0), 0, 1) shark = who.shark\n\
                who.whale = server.spawnAnimal(matrix.translation(1000, -30, 250), 1, 1) whale = who.whale end\n\
                if t == 1500 then server.killCharacter(who.shark) end end";
            let Some(mut lab) = Lab::new(script, &[]) else { return };
            lab.until(80);
            let (shark, whale) = (lab.id("shark"), lab.id("whale"));
            let from = [shark, whale].map(|id| lab.object(id).position());
            let heard = lab.hear(1400, &[80, 86, 108]);
            for (id, from) in [shark, whale].into_iter().zip(from) {
                let to = lab.object(id).position();
                let far = [0, 1, 2].map(|k| (to[k] - from[k]).powi(2)).iter().sum::<f64>().sqrt();
                let minds = heard.iter().filter(|(_, i)| i.type_id == 108 && word(i, 0) == id).count();
                let blobs: Vec<usize> = heard.iter().filter(|(_, i)| i.type_id == 80 && word(i, 0) == id).map(|(_, i)| i.body.len()).collect();
                println!("{id}: {from:.2?} to {to:.2?}, 108 x{minds}, 80 {blobs:?}");
                assert!(far > 10.0 && minds > 0, "{id}: {far} {minds}");
                assert!(!heard.iter().any(|(_, i)| i.type_id == 86 && word(i, 0) == id));
            }
            assert!(heard.iter().all(|(_, i)| i.type_id != 108 || i.body.len() == 44));
            lab.s.struck(shark, 50.0);
            let a = |lab: &Lab| lab.s.physics.as_ref().unwrap().animals.of(shark).unwrap().animal.clone();
            assert_eq!((a(&lab).state, a(&lab).alive), (sw_core::animal::state::FLEE, true));
            // Killed by a script it has no health and swims on (0x14064D070
            // writes nothing else).
            let heard = lab.hear(1502, &[100]);
            assert!(heard.iter().any(|(_, i)| word(i, 0) == shark) && a(&lab).alive);
            assert!(matches!(&lab.object(shark).body, Body::Animal { vitals, .. } if vitals.health == 0.0));
            let from = lab.object(shark).position();
            lab.until(1700);
            let to = lab.object(shark).position();
            assert!(a(&lab).alive && (to[0] - from[0]).hypot(to[2] - from[2]) > 2.0, "{from:?} {to:?}");
        });
    }

    /// A kraken: 58 bodies on their joints that swim together, its place
    /// the trunk's. One that is hurt cries, and dead it cries once more and
    /// sinks.
    #[test]
    fn a_kraken_swims_and_flees_when_it_is_hurt() {
        with_backend(Backend::Bullet, || {
            let script = "function act(t) if t == 0 then who.kraken = server.spawnAnimal(matrix.translation(1000, -100, 0), 4, 1) kraken = who.kraken end end";
            let Some(mut lab) = Lab::new(script, &[]) else { return };
            lab.until(60);
            let kraken = lab.id("kraken");
            let limbs = |lab: &Lab| {
                let physics = lab.s.physics.as_ref().unwrap();
                physics.animals.of(kraken).unwrap().limbs.iter().map(|b| physics.animal_frame(*b).unwrap().at).collect::<Vec<_>>()
            };
            let from = lab.object(kraken).position();
            let far = |a: [f64; 3], b: [f64; 3]| (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt();
            for _ in 0..6 {
                lab.until(lab.t + 300);
                let at = limbs(&lab);
                let there = lab.object(kraken).position();
                println!("{}: {there:.2?}, head {:.2?}, an arm's end {:.2?}", lab.t, at[57], at[7]);
                assert!(at.len() == 58 && far(at[0], there) < 0.01 && at.iter().all(|a| far(*a, there) < 80.0), "{at:?}");
            }
            assert!(far(from, lab.object(kraken).position()) > 10.0);
            // 400 of its health: anger enough (400 * 400 / 200).
            lab.s.struck(kraken, 400.0);
            let heard = lab.hear(lab.t + 2, &[108, 109, 162]);
            let kinds: Vec<u32> = heard.iter().map(|(_, i)| i.type_id).collect();
            assert!(kinds.contains(&109) && kinds.contains(&108), "{kinds:?}");
            let cry = heard.iter().find(|(_, i)| i.type_id == 162).expect("a cry");
            assert!([142, 143].contains(&word(&cry.1, 0)) && cry.1.body.len() == 48);
            lab.s.struck(kraken, 1e6);
            // Of so hard a blow angry as well.
            let heard = lab.hear(lab.t + 3, &[162]);
            assert_eq!(heard.len(), 2);
            let depth = lab.object(kraken).position()[1];
            lab.until(lab.t + 600);
            println!("dead: {depth:.2} to {:.2}", lab.object(kraken).position()[1]);
            assert!(lab.object(kraken).position()[1] < depth - 1.0);
        });
    }

    /// On the original server v1.15.33 (setting `sharks`) a shark 40 m
    /// from a swimming NPC came for it in the end: at 1.9 m it had it by
    /// the leg, with 20 of 100 gone at once and no more after that, and
    /// swam off with it 1.3 m from its middle.
    #[test]
    fn a_shark_takes_a_swimmer_by_the_leg() {
        with_backend(Backend::Bullet, || {
            let script = "function act(t) if t == 0 then man('swimmer', matrix.translation(1000, 0.5, 0))\n\
                who.shark = server.spawnAnimal(matrix.translation(1015, -4, 0), 0, 1) shark = who.shark end end";
            let Some(mut lab) = Lab::new(script, &[]) else { return };
            lab.configure(|cfg| cfg.sharks = true);
            lab.until(60);
            let (shark, swimmer) = (lab.id("shark"), lab.id("swimmer"));
            let apart = |lab: &Lab| {
                let (a, b) = (lab.object(shark).position(), lab.object(swimmer).position());
                [0, 1, 2].map(|k| (a[k] - b[k]).powi(2)).iter().sum::<f64>().sqrt()
            };
            let mut heard = Vec::new();
            // Each second it circles it makes up its mind one time in ten,
            // and then bites one time in four.
            while heard.is_empty() && lab.t < 20_000 {
                heard = lab.hear(lab.t + 1, &[109]);
            }
            println!("tick {}: {} m, {:?}", lab.t, apart(&lab), lab.vitals(swimmer));
            assert!(heard.iter().any(|(_, i)| (word(i, 0), word(i, 4)) == (shark, swimmer)), "{heard:?}");
            assert!(apart(&lab) < 3.0, "{}", apart(&lab));
            let from = lab.object(swimmer).position();
            lab.until(lab.t + 130);
            let to = lab.object(swimmer).position();
            println!("{from:.2?} to {to:.2?}, {} m, {:?}", apart(&lab), lab.vitals(swimmer).health);
            assert_eq!(lab.vitals(swimmer).health, 80.0);
            assert!(apart(&lab) < 2.0 && (to[0] - from[0]).hypot(to[2] - from[2]) > 1.0, "{}", apart(&lab));
            // Two to nineteen seconds after it took hold it lets go.
            let heard = lab.hear(lab.t + 1100, &[103, 109]);
            let let_go = heard.iter().position(|(_, i)| i.type_id == 109).expect("let go");
            assert_eq!((word(&heard[let_go].1, 0), word(&heard[let_go].1, 4), heard[let_go].1.body[8]), (shark, 0, 0));
            for (t, i) in &heard {
                println!("{t} {} {:?}", i.type_id, i.body.chunks_exact(4).map(|c| f32::from_le_bytes(c.try_into().unwrap())).collect::<Vec<_>>());
            }
        });
    }
}
