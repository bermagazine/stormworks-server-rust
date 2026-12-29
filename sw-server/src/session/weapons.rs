//! The host's part of weapons and projectiles
//! (`reference/notes/damage_weapons.md` 3, 4; `sw_core::projectile`,
//! `sw_core::logic::weapon`): what the vehicles' weapons made in their
//! tick, the flight of the projectiles (`sub_14049BF40`), their impacts
//! and blasts (`sub_14049EB80`) and what the host tells every peer of
//! them.
//!
//! A gun's shot is no event: every peer fires its own copy from the same
//! state. The host sends the casing it throws out (event 77, object type
//! 64, world step 0x1404F5D6B), the impacts of warheads and drums (event
//! 158), a drum's cook-off (166, and its rounds as 157), the EMP (116),
//! the damage its projectiles and blasts do (53), bombs going off (155)
//! and whole vehicles a blast destroys (despawned). The server's own
//! copy takes the events it sends as its hidden peer does.
//!
//! A vehicle's flare launcher is the host's too: it puts request 87 on
//! the host's own queue (`sub_140351230`, [`Fired::Flare`]).
//!
//! A round's ray meets a character only by the bone hit boxes of its
//! skeleton (`physics::characters`); a blast meets its capsules. PvP
//! (`damage_weapons.md` 5.1): the host alone decides a hit, in its present
//! (no lag compensation), and sends event 102; the victim's client applies
//! it (armour, head) and reports its health and death.
//!
//! Not ported: the effects only seen and heard (flashes, smoke, splashes,
//! sounds), fish as targets, the loose objects that have no body here
//! (`physics::movables`), the force on a casing as it leaves, and the
//! harness seat's own 10 kg body (`sub_140259980`, `seat_pose` 4 only),
//! which in the original is one more object a blast counts against its
//! body.

use sw_core::logic::weapon::Fired;
use sw_core::projectile::{self, Effect, Projectile, NO_OWNER};
use sw_proto::damage::{DetonateBomb, SpawnEmp, SpawnImpact, SpawnProjectile, VehicleDamage, VehicleWeaponDetonate};
use sw_proto::object::Body as ObjectBody;

use super::*;

/// The EMP of an EMP warhead: 3600 ticks, full within 250 m, none beyond
/// 500 m (`sub_14033CFA0`: `+28` 500.0, `+32` 3600; the world step sends
/// `+28 * 0.5` and `+28`).
const EMP_TICKS: u32 = 3600;
const EMP_REACH: f32 = 500.0;
/// With so many projectiles in flight, mod parts' scripts make no more: a
/// bound of this server's, each costs a ray every tick. Guns are not held to
/// it.
const SCRIPTED_MOST: usize = 4096;

impl Sessions {
    /// After the world's step: what the weapons made, a tick of flight of
    /// every projectile, then their impacts.
    pub(super) fn weapons_step(&mut self) {
        if self.physics.is_none() {
            // No world to fire into: what the ticks made is let go.
            if let Some(world) = self.world.as_mut() {
                for logic in world.spawned_mut().iter_mut().filter_map(|v| v.logic.as_mut()) {
                    logic.take_fired();
                }
            }
        }
        let fired = self.physics.as_mut().map_or_else(Vec::new, |p| p.take_weapon_fire());
        for (vehicle_id, f) in fired {
            self.weapon_fired(vehicle_id, f);
        }
        if self.projectiles.list.is_empty() && self.projectiles.impacts.is_empty() && self.projectiles.fuses.is_empty() {
            return;
        }
        let (Some(physics), Some(world)) = (self.physics.as_mut(), self.world.as_ref()) else {
            self.projectiles = Default::default();
            return;
        };
        for shell in self.projectiles.list.iter().filter(|p| p.age == 0) {
            self.noises.shell(shell.position, projectile::ammo_of(shell.ammo).mass);
        }
        let range = crate::physics::Range { physics, vehicles: world.spawned(), weather: Some(&self.sky.weather) };
        self.projectiles.fly(&range);
        let vehicle_damage = world.settings().is_some_and(|s| s.vehicle_damage);
        let player_damage = world.settings().is_some_and(|s| s.player_damage);
        let npc_damage = world.settings().is_some_and(|s| s.npc_damage);
        let mut seed = self.host_seed;
        let mut effects = Vec::new();
        {
            let mut field = crate::physics::Field { physics, vehicles: world.spawned(), vehicle_damage, player_damage, npc_damage, seed: &mut seed, boxes: Default::default() };
            let loose = &self.loose;
            let bomb_exists = |id: u32| loose.iter().any(|o| o.id as u32 == id && o.kind() == projectile::BOMB);
            self.projectiles.process(&mut field, true, bomb_exists, &mut effects);
        }
        physics.board_mut().blasts.append(&mut self.projectiles.heard);
        for (at, energy) in self.projectiles.noises.drain(..) {
            self.noises.shell(at, energy);
        }
        self.host_seed = seed;
        // The vehicles a blast destroys go after the pass (`sub_1404A1E80`
        // only marks them, rec+1 / rec+69, and appends their ids for
        // `sub_1404DBAC0`): the event 53 of the same blast is still told
        // of each of them first, as the original queues it.
        let mut destroyed = Vec::new();
        // Not the original's: the pushes go on each vehicle as one
        // (`Physics::push_blast`, `SW_BLAST_WHOLE=0` turns it off).
        let whole = !std::env::var("SW_BLAST_WHOLE").is_ok_and(|v| v == "0");
        let mut pushes = Vec::new();
        for effect in effects {
            match effect {
                Effect::Destroy { vehicle } => {
                    if !destroyed.contains(&vehicle) {
                        destroyed.push(vehicle);
                    }
                }
                Effect::Push { vehicle, body, force, at } if whole => pushes.push((vehicle, body, force, at)),
                other => self.impact_effect(other),
            }
        }
        if !pushes.is_empty() {
            if let Some(physics) = self.physics.as_mut() {
                physics.push_blast(&pushes);
            }
        }
        for vehicle in destroyed {
            self.impact_effect(Effect::Destroy { vehicle });
        }
    }

    /// What one weapon made, as the host makes it known.
    fn weapon_fired(&mut self, vehicle_id: u32, fired: Fired) {
        match fired {
            Fired::Projectile { scripted: true, .. } if self.projectiles.list.len() >= SCRIPTED_MOST => {}
            Fired::Projectile { ammo, kind, position, velocity, direction, fuse, .. } => {
                // Not the original's (`--scripts-near`): a player who holds
                // this vehicle without its scripts does not fire its guns on
                // his copy (their fire control is in the scripts), so he is
                // told the round as a drum's cook-off tells its own (157):
                // his client flies it and shows it. Damage stays the host's.
                let far = crate::sparse::stripped_for(vehicle_id);
                if !far.is_empty() {
                    let item = SpawnProjectile { ammo, kind, position, velocity, direction, fuse, parent: u32::MAX }.to_item();
                    for p in self.peers.iter_mut().filter(|p| far.contains(&p.peer_id) && p.state == PeerState::Loaded && p.update_at.is_some()) {
                        p.events.push(item.clone());
                    }
                }
                self.projectiles.spawn(Projectile::new(ammo, kind, position, velocity, direction, fuse, NO_OWNER));
            }
            Fired::Push { .. } => {}
            Fired::Casing { body, ammo, transform, velocity } => self.throw_casing(vehicle_id, body, ammo, transform, velocity),
            Fired::Impact { body, ammo, kind, position, direction, energy, destroys, local } => {
                let event = SpawnImpact { ammo, kind, position, direction, normal: [0.0; 3], energy, destroys, word: u16::MAX, vehicle_id, body, local };
                self.tell_everyone_item(&event.to_item());
                self.projectiles.push_impact(ammo, kind, position, direction, [0.0; 3], energy, destroys, Some((vehicle_id, body, local)));
            }
            Fired::Detonate { body, voxel } => {
                self.tell_everyone_item(&VehicleWeaponDetonate { vehicle_id, body, voxel }.to_item());
            }
            Fired::Burst { ammo, kind, position, velocity, direction } => {
                let event = SpawnProjectile { ammo, kind, position, velocity, direction, fuse: 0.0, parent: u32::MAX };
                self.tell_everyone_item(&event.to_item());
                self.projectiles.spawn(Projectile::new(ammo, kind, position, velocity, direction, 0.0, NO_OWNER));
            }
            Fired::Flare { request } => self.launch_flare(&request),
            Fired::Emp { position } => {
                self.tell_everyone_item(&SpawnEmp { position, ticks: EMP_TICKS, inner: EMP_REACH * 0.5, outer: EMP_REACH }.to_item());
                self.emp_own_copy(position, EMP_TICKS, EMP_REACH * 0.5, EMP_REACH);
            }
        }
    }

    /// Event 116 on the server's copy (`sub_1405FA3D0`): every body of a
    /// loaded vehicle, by the distance `d` of its centre of mass, hands its
    /// components `(int)((1 - clamp((d - inner) / (outer - inner), 0, 1))
    /// * ticks)` ([`sw_core::logic::Logic::emp`]). The characters' share
    /// (`ch+9312`) is not kept here.
    pub(crate) fn emp_own_copy(&mut self, position: [f64; 3], ticks: u32, inner: f32, outer: f32) {
        let (Some(world), Some(physics)) = (self.world.as_mut(), self.physics.as_ref()) else { return };
        for vehicle in world.spawned_mut().iter_mut() {
            let id = vehicle.id;
            let centres = vehicle.definition.centres.clone();
            let Some(logic) = vehicle.logic.as_mut() else { continue };
            for (body, centre) in centres.iter().enumerate() {
                let Some(at) = physics.body_world(id, body as u32, *centre, [0.0; 3]) else { continue };
                let d = ((position[0] - at[0]).powi(2) + (position[1] - at[1]).powi(2) + (position[2] - at[2]).powi(2)).sqrt() as f32;
                let n = ((1.0 - ((d - inner) / (outer - inner)).max(0.0).min(1.0)) * ticks as f32) as i32;
                logic.emp(body as u32, n);
            }
        }
    }

    /// The casing of a fired round (world step 0x1404F5D6B): an object of
    /// type 64 at the breech, of the ammunition's type, spent, living as
    /// long as the ammunition's table says (`+1064`), told to every peer.
    ///
    /// It moves at the ejection's velocity plus that of the gun's body: a
    /// casing is a body every vehicle meets, and one left at rest at the
    /// breech of a flying plane is rammed by it - a rotary cannon's sixty
    /// a second braked a plane from 400 km/h to 50.
    fn throw_casing(&mut self, vehicle_id: u32, gun_body: u32, ammo: u32, transform: [[f64; 3]; 4], velocity: [f32; 3]) {
        let carried = self.physics.as_ref().and_then(|p| p.piece_velocity(vehicle_id, gun_body)).unwrap_or([0.0; 3]);
        let movable_velocity = [0, 1, 2].map(|k| velocity[k] + carried[k] as f32);
        let Some(world) = self.world.as_mut() else { return };
        let mut m = [0.0f64; 16];
        for (k, column) in transform.iter().enumerate() {
            m[k * 4..k * 4 + 3].copy_from_slice(column);
        }
        m[15] = 1.0;
        let body = ObjectBody::Cartridge { cartridge_type: ammo, spent: true };
        let object = Object { lifespan: projectile::ammo_of(ammo).casing_life as i32, movable_velocity, ..Object::new(world.new_object_id(), body, m) };
        match object.encode() {
            Ok(data) => self.tell_everyone(&Event::AddObject { object_id: object.id as u32, data }),
            Err(e) => self.warn(format!("could not encode a casing: {e}")),
        }
        self.loose.push(object);
    }

    /// Request 94 `spawn_projectile` (a hand weapon's round), relayed as
    /// event 156 to the others: the server's copy makes it too (case 0x9D),
    /// in the world, or in the frame of its parent object, which owns it.
    /// Not the original's: one that is nowhere, or whose speed is no number,
    /// is not passed on (false).
    pub(super) fn spawn_projectile_request(&mut self, body: &[u8]) -> bool {
        let Some(p) = SpawnProjectile::read(body) else { return true };
        let sound = |v: [f32; 3]| crate::physics::placeable(v.map(f64::from));
        if !(crate::physics::placeable(p.position) && sound(p.velocity) && sound(p.direction) && p.fuse.is_finite()) {
            return false;
        }
        if p.parent == u32::MAX {
            self.projectiles.spawn(Projectile::new(p.ammo, p.kind, p.position, p.velocity, p.direction, p.fuse, NO_OWNER));
            return true;
        }
        let Some(parent) = self.character_by_id(p.parent) else { return true };
        let t = parent.transform;
        let l = p.position;
        let at = [0, 1, 2].map(|i| l[0] * t[i] + l[1] * t[4 + i] + l[2] * t[8 + i] + t[12 + i]);
        self.projectiles.spawn(Projectile::new(p.ammo, p.kind, at, p.velocity, p.direction, p.fuse, p.parent));
        true
    }

    /// What an impact makes the host do.
    fn impact_effect(&mut self, effect: Effect) {
        match effect {
            Effect::Push { vehicle, body, force, at } => {
                if let Some(physics) = self.physics.as_mut() {
                    physics.push_vehicle(vehicle, body, force, at);
                }
            }
            Effect::PushObject { id, force, at } => {
                if let Some(physics) = self.physics.as_mut() {
                    physics.push_movable(id, force, at);
                }
            }
            Effect::Damage { vehicle, body, at, amount, radius, fire_chance, effects } => {
                let Some(centre) = self.world.as_ref().and_then(|w| w.spawned().iter().find(|v| v.id == vehicle)).and_then(|v| v.definition.centres.get(body as usize).copied()) else { return };
                let Some(position) = self.physics.as_ref().and_then(|p| p.body_local(vehicle, body, centre, at)) else { return };
                // Each peer's event draws its own number (0x1404A0DF8);
                // the server's own copy draws once more.
                let mut seed = self.host_seed;
                let mut draw = || {
                    seed = seed.wrapping_mul(214_013).wrapping_add(2_531_011);
                    ((seed >> 16) & 0x7FFF) as f32 / 32767.0
                };
                let mut items = Vec::new();
                for p in self.peers.iter().filter(|p| p.state == PeerState::Loaded && p.update_at.is_some()) {
                    let ignite = fire_chance >= 0.0 && fire_chance >= draw() + 0.0;
                    items.push((p.peer_id, VehicleDamage { vehicle_id: vehicle, body, position, amount, radius, ignite, effects }.to_item()));
                }
                let ignite = fire_chance >= 0.0 && fire_chance >= draw();
                self.host_seed = seed;
                for (peer, item) in items {
                    if let Some(p) = self.peers.iter_mut().find(|p| p.peer_id == peer) {
                        p.events.push(item);
                    }
                }
                // The server's own draw sets its copy's body alight there
                // first (`sub_1403B01A0`).
                self.damage_own_copy(VehicleDamage { vehicle_id: vehicle, body, position, amount, radius, ignite, effects });
            }
            // `sub_1404F4E10` of v1.15.33, case 5: the point hit in the
            // body's frame, and in the blades' own as the normal.
            Effect::Strike { vehicle, body, object, at, amount, radius } => {
                let (Some(world), Some(physics)) = (self.world.as_ref(), self.physics.as_ref()) else { return };
                let vehicles = world.spawned();
                let Some(centre) = vehicles.iter().find(|v| v.id == vehicle).and_then(|v| v.definition.centres.get(body as usize).copied()) else { return };
                let Some(position) = physics.body_local(vehicle, body, centre, at) else { return };
                let Some(normal) = physics.blade_local(vehicles, vehicle, object, at) else { return };
                self.contact_vehicle(sw_proto::damage::VehicleContact {
                    kind: sw_core::damage::CONTACT_STRIKES_BLADE,
                    vehicle_id: vehicle,
                    body,
                    position,
                    normal,
                    amount,
                    flag: false,
                    radius,
                });
            }
            Effect::PushCharacter { id, force, at } => {
                if let Some(physics) = self.physics.as_mut() {
                    physics.push_character(id, force, at);
                }
            }
            Effect::HurtCharacter { id, amount, head, explosive, local } => {
                self.tell_everyone_item(&damage_character(id, amount, head, explosive, local));
                self.npc_struck(id, sw_core::vitals::Blow { amount, head, explosive, fire: false });
                self.struck(id, amount);
            }
            Effect::Destroy { vehicle } => {
                self.info(format!("vehicle {vehicle} destroyed by a blast"));
                self.despawn_vehicle(vehicle);
            }
            Effect::DetonateBomb { id, peer } => {
                self.tell_everyone_item(&DetonateBomb { object_id: id, peer }.to_item());
                self.detonate_bomb_object(id);
            }
        }
    }

    /// Event 154 on the server's copy (case 0x9B): an impact of
    /// ammunition 12, kind 1, energy 1 where the bomb is, along its up
    /// direction, which whole vehicles may go by; the bomb is deleted.
    pub(super) fn detonate_bomb_object(&mut self, id: u32) {
        let Some(at) = self.loose.iter().position(|o| o.id as u32 == id && o.kind() == projectile::BOMB) else { return };
        let bomb = self.loose.remove(at);
        let t = bomb.transform;
        let up = [t[4] as f32, t[5] as f32, t[6] as f32];
        let down = up.map(|v| -v);
        // Every peer deletes its own copy of the bomb on the event.
        self.projectiles.push_impact(12, projectile::kind::HIGH_EXPLOSIVE, bomb.position(), up, down, 1.0, true, None);
    }
}

/// Event 102 `damage_character` (`sub_1404A0A70` / `sub_1404A1E80` case 2,
/// serializer `sub_1401534B0`, 35 bytes): the character's object id, the
/// damage, a flag the host leaves 0 (`+24`), the head-shot flag, whether
/// the round was explosive, the point in the capsule's frame, and (0, 1,
/// 0). Its apply on the host's own copy (`sub_1405F8630`) changes nothing
/// of a remote player's character: only an NPC's (`+648`) or the peer's
/// own (`+9144`) entity takes the damage; the player's client does and
/// reports its health (request 57).
pub(crate) fn damage_character(id: u32, amount: f32, head: bool, explosive: bool, local: [f32; 3]) -> PoolItem {
    let mut body = Vec::with_capacity(35);
    body.extend(id.to_le_bytes());
    body.extend(amount.to_le_bytes());
    body.extend([0u8, u8::from(head), u8::from(explosive)]);
    for v in [local[0], local[1], local[2], 0.0, 1.0, 0.0] {
        body.extend(v.to_le_bytes());
    }
    PoolItem { type_id: 102, body }
}
