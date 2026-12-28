//! Armed characters on foot that an addon set against some teams
//! (`server.setAICharacterTargetTeam`, rules in `sw_core::gunman`): the
//! gun they take out, whom they see, and what the clients are told of it.
//! Addresses are those of v1.15.33. Read, not measured: the original does
//! none of it without the weapons DLC.

use super::*;
use crate::character as ch;
use sw_core::drive::ai::Target;
use sw_core::gunman::{self, Gunman, Prey, Seen};
use sw_core::projectile::Projectile;
use sw_proto::damage::SpawnProjectile;
use sw_proto::object::{Inventory, Item};
use sw_script::addon::AiRecord;

/// An NPC that has had a gun in its hands.
#[derive(Debug, Clone)]
pub(super) struct Fighter {
    man: Gunman,
    /// What the unsent slot 0 of its inventory has (`object+588`).
    bare: Item,
}

impl Fighter {
    /// What slot 0 has goes.
    pub(super) fn empties_hand(&mut self) -> Item {
        std::mem::replace(&mut self.bare, ch::from_core(sw_core::item::Item::EMPTY))
    }

    /// Its entity goes; what slot 0 has stays with the object.
    pub(super) fn leaves(&mut self) {
        self.man = Gunman::default();
    }
}

/// The requests the host puts to itself for an NPC.
pub(super) const SLOT: u32 = 76;
const SOUND: u32 = 82;
const FIRED: u32 = 94;
pub(super) const RELOAD: u32 = 98;

/// The item in the hands, taking a gun out when that is none: its slot's
/// number and what the hands had it from in this tick. The original means
/// to look through the slots but copies each into the one in use, so what
/// was there is lost (0x14060D2D0, the loop over ten slots of 28 bytes).
fn take_gun(bag: &mut Inventory, bare: &mut Item) -> Option<(u32, Option<u32>)> {
    let held = bag.active_item_index as u32;
    let item = |bag: &Inventory, bare: &Item, slot: u32| if slot == 0 { *bare } else { bag.items[slot as usize - 1] };
    if gunman::gun(item(bag, bare, held).item as i32).is_some() {
        return Some((held, None));
    }
    for slot in 0..10 {
        let seen = item(bag, bare, slot);
        match held {
            0 => *bare = seen,
            _ => bag.items[held as usize - 1] = seen,
        }
        if gunman::gun(seen.item as i32).is_some() {
            bag.active_item_index = slot as i32;
            return Some((held, Some(slot)));
        }
    }
    None
}

/// Event 195 `set_character_orientation_target`.
fn orientation_target(character: u32, aim: [f32; 2]) -> PoolItem {
    let mut body = [character.to_le_bytes(), aim[0].to_le_bytes(), aim[1].to_le_bytes()].concat();
    body.push(0);
    PoolItem { type_id: 195, body }
}

impl Sessions {
    /// The scene's tick of the guns NPCs have (0x140613750): a full magazine
    /// goes in, with its sound (`sub_1401E47F0`).
    pub(super) fn npc_guns_tick(&mut self) {
        if self.npc_guns.is_empty() {
            return;
        }
        let full: Vec<(u32, Item)> = self.npc_guns.iter_mut().filter_map(|(id, f)| f.man.tick().then_some((*id, f.bare))).collect();
        for (id, bare) in full {
            let Some(Body::Character { character, .. }) = self.npc_object(id).map(|o| &o.body) else { continue };
            let slot = character.inventory.active_item_index as u32;
            let mut item = ch::slot_of(&character.inventory, slot).unwrap_or(bare);
            let Some(gun) = gunman::gun(item.item as i32) else { continue };
            let mut sound = [id.to_le_bytes(), gun.magazine.to_le_bytes()].concat();
            sound.extend(9u16.to_le_bytes());
            sound.extend(b"secondary\x01");
            sound.extend([1.0f32.to_le_bytes(), 1.0f32.to_le_bytes()].concat());
            self.host_queue.push((SOUND, sound));
            let whole = sw_core::item::kind(item.item as i32).map_or(0, |k| k.uses);
            if (item.uses as i32) < whole {
                item.uses = whole as u32;
                let mut body = [id.to_le_bytes(), slot.to_le_bytes()].concat();
                body.extend(ch::to_core(item).bytes());
                self.host_queue.push((SLOT, body));
            }
        }
    }

    /// Event 38 or 158 on the host's own copy of an NPC.
    pub(super) fn npc_gun_told(&mut self, type_id: u32, body: &[u8]) {
        let word = |at: usize| body.get(at..at + 4).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]));
        let (Some(id), Some(what)) = (word(0), word(4)) else { return };
        if type_id == RELOAD {
            if let Some(fighter) = self.npc_guns.get_mut(&id) {
                fighter.man.reload(what);
            }
        } else if let (Some(item), Some(npc)) = (ch::read_item(&body[8..]), self.npc_object(id)) {
            ch::set_slot(npc, what, item);
        }
    }

    /// The end of `sub_14060D2D0`: a tick of a commanded character that
    /// steers nothing.
    pub(super) fn npc_fights(&mut self, id: u32, set: &AiRecord) {
        let ceasefire = self.world.as_ref().and_then(World::settings).map_or(true, |s| s.ceasefire);
        if set.target_teams == 0 || ceasefire || !self.weapon_dlc_enabled {
            return;
        }
        let Some(physics) = self.physics.as_ref() else { return };
        let stance = physics.stance(id);
        let on_foot = self.seats.seat_of(id).is_none();
        let fresh = || Fighter { man: Gunman::default(), bare: ch::from_core(sw_core::item::Item::EMPTY) };
        let mut fighter = self.npc_guns.get(&id).cloned().unwrap_or_else(fresh);
        let Some(Body::Character { vitals, character }) = self.npc_object(id).map(|o| &mut o.body) else { return };
        if vitals.health <= 0.0 {
            return;
        }
        let bag = &mut character.inventory;
        // Led, carried or seated (0x14060D2D0 for one whose seat is not
        // steered: `+652` not 0) it puts the gun away.
        let Some(stance) = stance.filter(|_| on_foot) else {
            if bag.active_item_index != 0 {
                bag.active_item_index = 0;
                self.tell_everyone_item(&ch::set_active_inventory_slot(id, 0));
            }
            return;
        };
        let taken = take_gun(bag, &mut fighter.bare);
        let item = taken.map(|(held, _)| ch::slot_of(bag, held).unwrap_or(fighter.bare));
        if let Some((_, Some(slot))) = taken {
            self.tell_everyone_item(&ch::set_active_inventory_slot(id, slot));
        }
        if let (Some((held, _)), Some(item)) = (taken, item) {
            if let Some(gun) = gunman::gun(item.item as i32) {
                let mut rounds = item.uses as i32;
                self.npc_shoots(id, set.target_teams, &gun, &mut rounds, &stance, &mut fighter.man);
                if held == 0 {
                    fighter.bare.uses = rounds as u32;
                } else if let Some(Body::Character { character, .. }) = self.npc_object(id).map(|o| &mut o.body) {
                    character.inventory.items[held as usize - 1].uses = rounds as u32;
                }
            }
        }
        self.npc_guns.insert(id, fighter);
    }

    fn npc_shoots(&mut self, id: u32, teams: u32, gun: &gunman::Gun, rounds: &mut i32, stance: &gunman::Stance, man: &mut Gunman) {
        if (self.network_tick ^ id) & 0x1F == 0 {
            man.prey = self.npc_seeks(id, teams, stance);
        }
        let Some(target) = self.prey_at(man) else { return };
        let act = man.act(gun, rounds, stance, &target);
        let Some(aim) = act.aim else { return };
        if let Some(physics) = self.physics.as_mut() {
            physics.npc_aims(id, aim);
        }
        self.tell_everyone_item(&orientation_target(id, aim));
        if let Some(ticks) = act.reload {
            self.host_queue.push((RELOAD, [id.to_le_bytes(), ticks.to_le_bytes()].concat()));
        }
        let Some(shot) = act.shot else { return };
        self.projectiles.spawn(Projectile::new(gun.ammo, 0, shot.at, shot.velocity, shot.direction, 0.0, id));
        // From where the shooter is, not turned with it, though the
        // clients take it for a place in its frame.
        let position = [0, 1, 2].map(|k| shot.at[k] - stance.at[k]);
        let told = SpawnProjectile { ammo: gun.ammo, kind: 0, position, velocity: shot.velocity, direction: shot.direction, fuse: 0.0, parent: id };
        self.host_queue.push((FIRED, told.to_item().body));
    }

    /// Whom of the teams `teams` it sees (`sub_14060BF00`).
    fn npc_seeks(&self, id: u32, teams: u32, stance: &gunman::Stance) -> Prey {
        let (Some(physics), Some(addons)) = (self.physics.as_ref(), self.addons.as_ref()) else { return Prey::None };
        let foe = |team: u32| team < 30 && teams >> team & 1 != 0;
        let players = self.peers.iter().filter_map(|p| p.character.as_ref()).chain(self.departed.iter().map(|(_, c)| c));
        let living = players.chain(&self.loose).filter_map(|o| {
            let (Body::Character { vitals, .. } | Body::Creature { vitals, .. }) = &o.body else { return None };
            let team = addons.orders(o.id as u32).team;
            (o.id as u32 != id && vitals.health > 0.0 && foe(team)).then(|| Seen { who: Prey::Living(o.id as u32), at: o.position(), team })
        });
        let vehicles = self.world.iter().flat_map(|w| w.spawned()).filter_map(|v| {
            let team = addons.vehicle_team(v.id);
            let craft = (!v.definition.is_static && foe(team)).then(|| physics.craft(v))??;
            Some(Seen { who: Prey::Vehicle(v.id), at: craft.at, team })
        });
        let facing = [stance.axes[6], stance.axes[7], stance.axes[8]];
        gunman::seek(stance.at, facing, teams, living.chain(vehicles), |seen| physics.plain_sight(id, stance.at, seen))
    }

    /// Where what it fires at is and how fast it moves (`sub_14060C640`).
    fn prey_at(&self, man: &Gunman) -> Option<Target> {
        let physics = self.physics.as_ref()?;
        match man.prey {
            Prey::None => None,
            Prey::Living(id) => match physics.character_moves(id) {
                Some((at, velocity)) => Some(Target { at: physics.stomach(id).unwrap_or(at), velocity }),
                None => physics.creature_moves(id).map(|(at, velocity)| Target { at, velocity }),
            },
            Prey::Vehicle(id) => {
                let vehicle = self.world.as_ref()?.spawned().iter().find(|v| v.id == id)?;
                let (low, high) = physics.main_box(vehicle)?;
                let at = [0, 1, 2].map(|k| (high[k] - low[k]) * f64::from(man.spot[k]) + low[k]);
                Some(Target { at, velocity: physics.craft(vehicle)?.velocity.map(f64::from) })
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

    fn float(item: &PoolItem, at: usize) -> f32 {
        f32::from_bits(word(item, at))
    }

    fn item(kind: i32) -> Item {
        ch::from_core(sw_core::item::Item::new(kind, [255; 4]))
    }

    /// Looking for a gun, the slot in use is written over.
    #[test]
    fn taking_a_gun_out_overwrites_the_slot_in_use() {
        let empty = item(0);
        let mut bag = Inventory { active_item_index: 3, items: [empty; 10] };
        (bag.items[2], bag.items[4]) = (item(6), item(39));
        let mut bare = empty;
        assert_eq!(take_gun(&mut bag, &mut bare), Some((3, Some(5))));
        assert_eq!((bag.active_item_index, bag.items[2].item, bag.items[4].item), (5, 39, 39));
        assert_eq!(take_gun(&mut bag, &mut bare), Some((5, None)));
        // Without a gun it is the ninth that lands there.
        let mut bag = Inventory { active_item_index: 3, items: [empty; 10] };
        (bag.items[2], bag.items[8], bag.items[9]) = (item(6), item(15), item(39));
        assert_eq!(take_gun(&mut bag, &mut bare), None);
        assert_eq!((bag.active_item_index, bag.items[2].item), (3, 15));
    }

    /// A guard with an SMG of three rounds, set against the team of a man
    /// ahead of it, and one of no team nearer: nothing without the DLC or
    /// under a ceasefire; then it takes the gun out (39), turns (195), fires
    /// every third tick (156), changes the magazine (158, then 41 and 38),
    /// and stops when the man is dead.
    #[test]
    fn a_guard_fires_at_the_team_it_is_set_against() {
        with_backend(Backend::Bullet, || {
            let script = "function act(t) if t == 0 then man('guard', at(24, -9.4, -3)) man('foe', at(24, -9.4, 7)) man('friend', at(25.5, -9.4, 2))\n\
                server.setCharacterItem(guard, 1, 37, false, 3, 0) server.setCharacterData(guard, 100, false, true)\n\
                server.setAICharacterTeam(foe, 2) server.setAICharacterTargetTeam(guard, 2, true) end end";
            let Some(mut lab) = Lab::new(script, &[]) else { return };
            const TOLD: [u32; 6] = [38, 39, 41, 156, 158, 195];
            lab.configure(|cfg| cfg.ceasefire = false);
            lab.until(5);
            assert!(lab.hear(70, &TOLD).is_empty());
            lab.s.weapon_dlc_enabled = true;
            lab.configure(|cfg| cfg.ceasefire = true);
            assert!(lab.hear(140, &TOLD).is_empty());
            lab.configure(|cfg| cfg.ceasefire = false);
            let (guard, foe) = (lab.id("guard"), lab.id("foe"));
            let heard = lab.hear(400, &TOLD);
            let of = |kind: u32| heard.iter().filter(|(_, i)| i.type_id == kind && word(i, 0) == guard || i.type_id == 156 && kind == 156).collect::<Vec<_>>();
            println!("{:?}", heard.iter().filter(|(_, i)| i.type_id != 195).map(|(t, i)| (*t, i.type_id)).collect::<Vec<_>>());
            println!("friend {} foe {}", lab.vitals(lab.id("friend")).health, lab.vitals(foe).health);
            let slots = of(39);
            assert_eq!((slots.len(), word(&slots[0].1, 4)), (1, 1));
            let turns = of(195);
            assert!(turns.len() > 10 && turns[0].1.body.len() == 13 && float(&turns[0].1, 4).abs() < 0.5, "{:?}", turns.first());
            let shots = of(156);
            let shot = SpawnProjectile::read(&shots[0].1.body).unwrap();
            assert_eq!((shot.ammo, shot.kind, shot.parent, shot.fuse), (4, 0, guard, 0.0));
            assert!((shot.velocity[2] - 650.0).abs() < 5.0 && shot.position.iter().all(|v| v.abs() < 1.5), "{shot:?}");
            assert_eq!(shots[1].0 - shots[0].0, 3);
            assert_eq!(shots[2].0 - shots[1].0, 3);
            if shots.len() > 3 {
                let changes = of(158);
                assert_eq!((word(&changes[0].1, 4), changes[0].0 - shots[2].0), (100, 3));
                let (sound, slot) = (of(41), of(38));
                assert_eq!((word(&sound[0].1, 4), &sound[0].1.body[8..20]), (38, &b"\x09\x00secondary\x01"[..]));
                assert_eq!((word(&slot[0].1, 4), word(&slot[0].1, 8), word(&slot[0].1, 16)), (1, 37, 40));
                assert!(shots[3].0 > slot[0].0);
            }
            assert_eq!(lab.vitals(lab.id("friend")).health, 100.0);
            assert_eq!(lab.vitals(foe).health, 0.0);
            assert!(heard.last().unwrap().0 < 390, "it goes on: {:?}", heard.last());
        });
    }
}
