//! What an erupting volcano does on the server (`sw_core::volcano`,
//! `reference/notes/weather_waves.md` 5.5): its tick, its cloud on what it
//! reaches and the rocks it throws. What makes one erupt and what clients
//! are told of them is [`super::nature`]'s.
//!
//! An animal or a creature without a body (under rapier) burns where its
//! object is.

use super::*;
use sw_core::fish::crt_rand;
use sw_core::volcano::{self, Stage, Volcano, ROCK};
use sw_proto::damage::VehicleContact;

use crate::physics::volcano::Whose;
use crate::session::weapons::damage_character;

/// A rock lives 30 ticks at least and 1800 at most, and between them until
/// its velocity changes by more than 5 m/s in a tick (`sub_14049BFF0`).
const ROCK_FLIES: i32 = 30;
const ROCK_LIVES: i32 = 1800;
const ROCK_HITS: f32 = 5.0;
/// What it goes off with, for its size.
const ROCK_MAGNITUDE: f32 = 10.0;

/// `(rand() & 0x7FFF) / 32767.0`.
fn part() -> f32 {
    crt_rand() as f32 / 32767.0
}

/// Event 102 of the cloud: the first of its three flags is set here and
/// nowhere else (`sub_1404C22F0`).
fn burn(id: u32) -> PoolItem {
    let mut item = damage_character(id, volcano::BURNS, false, false, [0.0; 3]);
    item.body[8] = 1;
    item
}

/// An animal's health on its way to everybody and back to the host's own
/// copy ([`Sessions::health_told`]).
#[derive(Debug)]
pub(super) struct HealthEcho {
    id: u32,
    health: f32,
    told: bool,
}

impl HealthEcho {
    pub(super) fn new(id: u32, health: f32) -> HealthEcho {
        HealthEcho { id, health, told: false }
    }

    /// Event 103 `sync_character_health`: the id, damaged (1), the health,
    /// the ticks incapacitated, oxygen and temperature, 0 for an animal.
    fn event(&self) -> PoolItem {
        let mut body = Vec::with_capacity(21);
        body.extend(self.id.to_le_bytes());
        body.push(1);
        body.extend(self.health.to_le_bytes());
        body.extend([0; 12]);
        PoolItem { type_id: 103, body }
    }
}

impl Sessions {
    /// The volcanoes' tick and the rocks they throw (`sub_140547AD0`,
    /// before the oil on the sea).
    pub(super) fn volcano_step(&mut self) {
        if self.volcanoes.is_empty() {
            return;
        }
        let mut all = std::mem::take(&mut self.volcanoes);
        for v in &mut all {
            match v.tick() {
                Stage::Quiet => {}
                // `sub_14026E640`, as `server.spawnExplosion` makes one.
                Stage::Explodes => self.spawn_explosion(v.position, volcano::EXPLOSION),
                Stage::Runs => {
                    // One of a world that was kept while it erupted.
                    if !v.is_loaded() {
                        let rom = self.physics.as_ref().and_then(|p| p.rom()).map(std::path::Path::to_owned);
                        v.load(rom.as_deref());
                    }
                    self.sweep(v);
                    v.settle();
                }
            }
        }
        for v in &mut all {
            if let Some(rock) = v.rock(crt_rand) {
                self.throw_rock(rock);
            }
        }
        if let Some(physics) = self.physics.as_mut() {
            let smoke = &mut physics.board_mut().smoke;
            smoke.clear();
            smoke.extend(all.iter().filter_map(Volcano::smoke));
        }
        self.volcanoes = all;
    }

    /// The cloud on what it reaches (`sub_1404C22F0`): it pushes what it
    /// takes hold of, and in the thick of it a vehicle's body takes a
    /// contact of 500 to 1000 every sixteenth tick, a character 3 of
    /// damage a tick.
    pub(super) fn sweep(&mut self, v: &Volcano) {
        let Some(physics) = self.physics.as_mut() else { return };
        let mut burnt = Vec::new();
        for r in physics.reached(v.position, v.reach()) {
            let hold = v.hold(r.at);
            if !(hold > 0.0) {
                continue;
            }
            physics.sweep(r.body, r.at, v.push(r.at, hold));
            if hold >= 1.0 {
                burnt.push(r.whose);
            }
        }
        // Who is in a compartment is not burnt, but in his body's first.
        if let Some(world) = self.world.as_ref() {
            burnt.retain(|whose| !matches!(whose, Whose::Character(id) if physics.npc_sheltered(world.spawned(), *id)));
        }
        // The original goes by their bodies: one of an animal's, three of a
        // creature's (the trunk and its two balls, `sub_14046E230`), each
        // of which is an event.
        let living = self.loose.iter().filter_map(|object| {
            let id = object.id as u32;
            let bodies = match object.body {
                Body::Animal { .. } if physics.animals.of(id).is_none() => 1,
                Body::Creature { .. } if physics.creatures.of(id).is_none() => 3,
                _ => return None,
            };
            (v.hold(object.position()) >= 1.0).then_some((id, bodies))
        });
        for (id, bodies) in living.collect::<Vec<_>>() {
            for _ in 0..bodies {
                self.tell_everyone_item(&burn(id));
                self.struck(id, volcano::BURNS);
            }
        }
        let damaged = self.world.as_ref().and_then(World::settings).is_some_and(|s| s.vehicle_damage);
        let tick = self.network_tick;
        for whose in burnt {
            match whose {
                Whose::Vehicle { vehicle, body } if damaged && body.wrapping_add(tick) & 0xF == 0 => self.singe(vehicle, body),
                Whose::Character(id) => {
                    self.tell_everyone_item(&burn(id));
                    self.npc_struck(id, sw_core::vitals::Blow { amount: volcano::BURNS, head: false, explosive: false, fire: true });
                }
                Whose::Beast(id) => {
                    self.tell_everyone_item(&burn(id));
                    self.struck(id, volcano::BURNS);
                }
                _ => {}
            }
        }
    }

    /// The host asks itself to tell an animal's health it has just worked
    /// out (request 57, `sub_14064D5A0`): a tick later that is event 103 to
    /// everybody (`sub_140659070`), which its own copy takes a tick after
    /// that (`sub_14064E080`). By then it is two ticks old, so of the hits
    /// that come tick after tick every other one is lost [C].
    pub(super) fn health_told(&mut self) {
        for mut echo in std::mem::take(&mut self.health_echoes) {
            if !echo.told {
                self.tell_everyone_item(&echo.event());
                echo.told = true;
                self.health_echoes.push(echo);
            } else if let Some(Body::Animal { vitals, .. }) = self.loose_mut(echo.id).map(|o| &mut o.body) {
                vitals.health = echo.health;
                if let Some(a) = self.physics.as_mut().and_then(|p| p.animals.of_mut(echo.id)) {
                    a.animal.arms.dies = a.animal.alive && echo.health <= 0.0;
                    a.animal.alive = echo.health > 0.0;
                }
            }
        }
    }

    /// A random line through a vehicle: where it meets it first, a
    /// contact, told as the body's that is in the cloud.
    fn singe(&mut self, vehicle_id: u32, body: u32) {
        let (Some(physics), Some(world)) = (self.physics.as_ref(), self.world.as_ref()) else { return };
        let Some(vehicle) = world.spawned().iter().find(|v| v.id == vehicle_id) else { return };
        let Some(voxel) = physics.struck(vehicle, part) else { return };
        let (Some(logic), Some(centre)) = (vehicle.logic.as_ref(), vehicle.definition.centres.get(body as usize)) else { return };
        let blades = (0..vehicle.definition.bodies.len() as u32).any(|b| logic.has_blades_at(b, voxel));
        let position = [0, 1, 2].map(|k| voxel[k] as f32 * 0.25 - centre[k]);
        let amount = part() * 500.0 + 500.0;
        self.contact_vehicle(VehicleContact {
            kind: if blades { sw_core::damage::CONTACT_STRIKES_BLADE } else { sw_core::damage::CONTACT_DAMAGES },
            vehicle_id,
            body,
            position,
            normal: [0.0; 3],
            amount,
            flag: false,
            radius: sw_core::damage::radius_of(amount),
        });
    }

    /// A rock: an object of type 70 at its size, told to everybody, and
    /// its throw. It is to be discarded (`obj+5`, 0x140547AD0): out of the
    /// players' reach it goes for good.
    fn throw_rock(&mut self, rock: volcano::Rock) {
        let Some(world) = self.world.as_mut() else { return };
        let id = world.new_object_id();
        let object = Object {
            movable_scale: rock.size,
            is_discard: true,
            ..Object::new(id, sw_proto::object::Body::Other(ROCK), sw_script::addon::translation(rock.at))
        };
        self.add_loose(object);
        if let Some(physics) = self.physics.as_mut() {
            physics.keep_movables(&self.loose);
            physics.throw_movable(id as u32, rock.push, rock.on);
        }
    }

    /// The rocks' tick (`sub_14049BFF0`, type 70): one that has hit
    /// something goes off where it is (event 117), and is gone.
    pub(super) fn rocks_step(&mut self) {
        let Some(physics) = self.physics.as_ref() else { return };
        let mut gone = Vec::new();
        for (i, rock) in self.loose.iter_mut().enumerate().filter(|(_, o)| o.kind() == ROCK) {
            let Some((_, now, _)) = physics.movable_state(rock.id as u32) else { continue };
            let was = std::mem::replace(&mut rock.movable_velocity, now);
            let d = [now[0] - was[0], now[1] - was[1], now[2] - was[2]];
            let changed = (d[1] * d[1] + d[0] * d[0] + d[2] * d[2]).sqrt();
            if rock.time_alive > ROCK_FLIES && (changed > ROCK_HITS || rock.time_alive > ROCK_LIVES) {
                gone.push(i);
            }
        }
        for i in gone.into_iter().rev() {
            let rock = self.loose.remove(i);
            let (at, magnitude) = (rock.position(), rock.movable_scale * ROCK_MAGNITUDE);
            self.tell_everyone_item(&sw_proto::damage::SpawnExplosion { position: at, magnitude, size: 0.0 }.to_item());
            self.explode(at, magnitude, 0.0);
            self.tell_everyone(&Event::RemoveObject { object_id: rock.id as u32 });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// With bodies they burn and are pushed by those, an NPC as well: a
    /// creature by its trunk and two balls.
    #[test]
    fn the_cloud_takes_hold_of_the_hosts_own_by_their_bodies() {
        use crate::session::lab::Lab;
        use sw_core::space::{with_backend, Backend};
        with_backend(Backend::Bullet, || {
            let script = "function act(t) if t == 0 then man('one', at(4, 0.5, -6))\n\
                who.dog = server.spawnCreature(at(7, 0.5, -6), 21, 1) dog = who.dog end end";
            let Some(lab) = Lab::new(script, &[]) else { return };
            let mut lab = lab.arid();
            // Nothing harms him in his first second.
            lab.until(120);
            let ids = ["one", "dog"].map(|name| lab.id(name));
            let mut v = Volcano::default();
            (v.erupting, v.capable, v.progress, v.eruption_radius) = (true, true, [0.3, 0.3], 500.0);
            for (id, bodies) in ids.into_iter().zip([1..=3, 3..=3]) {
                let at = lab.object(id).position();
                v.position = [at[0] - 20.0, 100.0, at[2]];
                let before = lab.vitals(id).health;
                // As within a tick: only then is anybody told.
                lab.s.peers[0].update_at = Some(0);
                lab.s.sweep(&v);
                let told = std::mem::take(&mut lab.s.peers[0].events);
                lab.s.peers[0].update_at = None;
                let burnt = told.iter().filter(|i| i.type_id == 102 && i.body[..4] == id.to_le_bytes()).count();
                lab.until(lab.t + 2);
                println!("{burnt} of {id}, {before} to {}", lab.vitals(id).health);
                assert!(bodies.contains(&burnt), "{burnt}");
                assert!(lab.vitals(id).health < before);
            }
        });
    }

    /// An animal in the thick of the cloud loses 3 a tick, a creature that
    /// for each of its three bodies, everybody told each time; one the
    /// cloud has not come to nothing (`sub_1404C22F0`).
    #[test]
    fn the_cloud_burns_animals_and_creatures() {
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        s.set_physics(None);
        let vitals = || sw_proto::object::Vitals { health: 100.0, max_health: 100.0, ..Default::default() };
        let bodies = [
            (Body::Animal { vitals: vitals(), animal_type: 0, scale: 1.0, is_perch: false }, 20.0),
            (Body::Creature { vitals: vitals(), creature_type: 28, scale: 1.0 }, 30.0),
            (Body::Animal { vitals: vitals(), animal_type: 0, scale: 1.0, is_perch: false }, 900.0),
        ];
        for (id, (body, x)) in (9000..).zip(bodies) {
            s.add_loose(Object::new(id, body, sw_script::addon::translation([x, 5.0, 0.0])));
        }
        let mut v = Volcano::default();
        (v.erupting, v.capable, v.progress, v.eruption_radius) = (true, true, [0.3, 0.3], 500.0);
        assert_eq!([20.0, 30.0, 900.0].map(|x| v.hold([x, 5.0, 0.0])), [1.0, 1.0, 0.0]);
        s.sweep(&v);
        let health: Vec<f32> = s
            .loose
            .iter()
            .filter_map(|o| match &o.body {
                Body::Animal { vitals, .. } | Body::Creature { vitals, .. } => Some(vitals.health),
                _ => None,
            })
            .collect();
        assert_eq!(health, [97.0, 91.0, 100.0]);
        // What is told of it is two ticks old when it comes back: the
        // animal of the lab lost 3 in every other tick, and had 3 more for
        // one tick after the last (1844 -> 1497, 1845 -> 1494, 1847 -> 1491).
        let mut seen = Vec::new();
        for tick in 0..8 {
            s.health_told();
            if tick < 5 {
                s.sweep(&v);
            }
            let Body::Animal { vitals, .. } = &s.loose[0].body else { unreachable!() };
            seen.push(vitals.health);
        }
        assert_eq!(seen, [94.0, 94.0, 91.0, 91.0, 88.0, 91.0, 88.0, 88.0]);
        assert!(s.health_echoes.is_empty());
        let told = HealthEcho { id: 7, health: 3.0, told: false }.event();
        assert_eq!((told.type_id, &told.body[..]), (103, &[7, 0, 0, 0, 1, 0, 0, 64, 64, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0][..]));
        assert_eq!((burn(7).type_id, &burn(7).body[..12]), (102, &[7, 0, 0, 0, 0, 0, 64, 64, 1, 0, 0, 0][..]));
    }
}
