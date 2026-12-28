//! Damage to vehicles as the server's own copy takes it
//! (`reference/notes/damage_weapons.md`, 1 and 6).
//!
//! In the original every peer applies a damage event to its own copy of a
//! vehicle, and the host's hidden peer is one of them: the host finds that
//! something was hit and queues the event to every peer, itself included
//! (`server+448`). Here the server applies what it tells everybody to its
//! copy at once ([`Sessions::damage_vehicle`], [`Sessions::contact_vehicle`])
//! and a relayed repair (request 9 -> event 25, `relay`) as it passes it
//! on. Each component whose damage changed is told to the addons with
//! `onVehicleDamaged` (`sub_1404C4650`), and the vehicle's state block
//! carries the new values for whoever is given the state later.

use sw_core::damage::Changed;
use sw_proto::damage::{DamageRaycast, Repair, SpawnEmp, SpawnExplosion, VehicleContact, VehicleDamage};
use sw_script::addon::Arg;

use super::*;

/// Where a vehicle was met, as a contact names it.
struct ContactPlace {
    /// The body of the document.
    body: u32,
    /// In the body's space, from its centre of mass.
    position: [f32; 3],
    /// A cell within one of the point burns (`sub_1403A53C0`).
    burns: bool,
}

impl Sessions {
    /// Request 9 `repair_vehicle` on the server's copy (event 25,
    /// `sub_1405F46E0`): the component at the voxel is found in the body,
    /// and every damaged component within 3 voxels of it mends by the
    /// amount. The relay to everybody is `relay`'s.
    pub(super) fn repair_vehicle(&mut self, body: &[u8]) {
        let Some(r) = Repair::read(body) else { return };
        let mut changed = Vec::new();
        let Some(vehicle) = self.world.as_mut().and_then(|w| w.spawned_mut().iter_mut().find(|v| v.id == r.vehicle_id)) else { return };
        if r.body as usize >= vehicle.definition.bodies.len() {
            return;
        }
        let Some(logic) = vehicle.logic.as_mut() else { return };
        logic.repair_damage(r.body, r.voxel, r.amount, sw_core::damage::REPAIR_RADIUS, &mut changed);
        self.vehicle_damaged(r.vehicle_id, changed);
    }

    /// Event 53 `add_vehicle_damage` to everybody, and on the server's own
    /// copy (`sub_1403B03C0`): the position is in the body's space, from
    /// its centre of mass.
    pub(crate) fn damage_vehicle(&mut self, event: VehicleDamage) {
        self.tell_everyone_item(&event.to_item());
        self.damage_own_copy(event);
    }

    /// Event 53 on the server's own copy alone (case 0x35 of the
    /// dispatcher): its first flag sets the body alight there first
    /// (`sub_1403B01A0`).
    pub(crate) fn damage_own_copy(&mut self, event: VehicleDamage) {
        let mut changed = Vec::new();
        if let Some((logic, centre)) = self.vehicle_damage_of(event.vehicle_id, event.body) {
            let at = grid(event.position, centre);
            if event.ignite {
                logic.ignite(event.body, at);
            }
            logic.damage_mut().apply(event.body, at, event.amount, event.radius, &mut changed);
        }
        self.vehicle_damaged(event.vehicle_id, changed);
    }

    /// Event 52 `add_vehicle_physics_contact` to everybody and on the
    /// server's own copy: kind 1 removes the active blade identified by
    /// its local contact point; every other kind damages as the body's
    /// tick makes it.
    pub(crate) fn contact_vehicle(&mut self, event: VehicleContact) {
        let mut changed = Vec::new();
        // Not the original's (`SW_SATURATED_CONTACTS=1` tells them all): a
        // contact that changed the damage of nothing on the server's copy -
        // every component in its sphere at its most, or the amount dampened
        // away - and made no hole changes nothing on a client's either, and
        // is not told.
        static TELL_ALL: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        let tell_all = *TELL_ALL.get_or_init(|| std::env::var("SW_SATURATED_CONTACTS").is_ok_and(|v| v == "1"));
        let (mut known, mut holed) = (false, false);
        if let Some((logic, centre)) = self.vehicle_damage_of(event.vehicle_id, event.body) {
            known = true;
            let at = grid(event.position, centre);
            if event.kind == sw_core::damage::CONTACT_STRIKES_BLADE {
                logic.strike_rotor_blade(event.body, at, event.normal);
                self.tell_everyone_item(&event.to_item());
                return;
            }
            // The event's flag (`+56`, the other side burns there) never
            // sets this one alight: the apply (`sub_1403B1DC0`) writes the
            // record's flag `+36`, which the body's tick would ignite by
            // (`sub_1403AF550`, 0x1403AFD1A), as 0 - the original's own
            // way, kept.
            holed = logic.damage_mut().contact(event.body, at, event.amount, event.radius, &mut changed);
        }
        if tell_all || !known || holed || !changed.is_empty() {
            self.tell_everyone_item(&event.to_item());
        }
        self.vehicle_damaged(event.vehicle_id, changed);
    }

    /// Request 99 `damage_raycast` (handler at 0x14069FDBE): the closest
    /// thing on the ray from the first point to the second (`sub_1400F4A50`,
    /// group 0x7F, mask 0xFF); when that is a body of a loaded vehicle, a
    /// contact of kind 0 is queued on the world's list (`game+0x121A0`, the
    /// scene's +320, `sub_1406CCB70`): the amount as sent, a radius of
    /// `min(amount / 2000, 4)`, the point hit in the body's space, no
    /// normal, no flag. The end of the world step makes it event 52 to
    /// everybody (0x1404F5F77), here at once. No setting is tested on this
    /// way, `vehicle_damage` neither.
    ///
    /// The body of the document hit is, of the bodies the piece hit holds,
    /// the first with a component at the voxel hit, else the piece's first
    /// [I]: the original's rigid bodies are the document's bodies, each hit
    /// on its own.
    pub(super) fn damage_raycast(&mut self, body: &[u8]) {
        let Some(ray) = DamageRaycast::read(body) else { return };
        self.damage_along(ray.from, ray.to, ray.amount);
    }

    /// What request 99 does with its ray (from a player or from the
    /// host's own peer, as a tornado sends it).
    pub(super) fn damage_along(&mut self, from: [f64; 3], to: [f64; 3], amount: f32) {
        let Some(hit) = self.physics.as_ref().and_then(|p| p.ray_at_vehicle(from, to)) else { return };
        self.contact_at(&hit, amount);
    }

    /// The collisions of the tick's step (`crate::physics::Physics::
    /// collisions`, the original's contact callback `sub_1404F70F0`, then
    /// `sub_1404F8940` for each pair): each a contact of kind 0 where the
    /// body was met, told to everybody as event 52 (at the end of the world
    /// step, 0x1404F5F77) and taken by the server's copy. Its flag (`+44`)
    /// is whether the other side burns within a cell of where it was met
    /// (`sub_1403A53C0`, worked out by both `sub_1404F7A90` and
    /// `sub_1404F7E00`). A hard pair gives each side its damage; a light
    /// pair gives a side a contact of amount and radius 0 only when the
    /// other side burns there - what the original would set alight by,
    /// were it not that the apply writes the flag away (`contact_vehicle`):
    /// a burning vehicle touching another never sets it alight.
    pub(super) fn collision_damage(&mut self) {
        let on = self.world.as_ref().and_then(|w| w.settings()).is_some_and(|s| s.vehicle_damage);
        let check_joints = self.network_tick % 120 == 0;
        let unstick_due = self.network_tick % 10 == 5 && !std::env::var("SW_UNSTICK_JOINTS").is_ok_and(|v| v == "0");
        let (collisions, strikes, loose) = {
            let Some(world) = self.world.as_ref() else { return };
            let Some(physics) = self.physics.as_mut() else { return };
            let mut collisions = physics.collisions(on);
            // An invulnerable vehicle's side is not worked out, hard or
            // light (`sub_14054C180`, `sub_14054C4F0` of v1.15.33: `!rec+72`).
            if !collisions.is_empty() {
                let spared: Vec<u32> = world.spawned().iter().filter(|v| v.record.invulnerable).map(|v| v.id).collect();
                collisions.retain(|c| !spared.contains(&c.at.vehicle_id));
            }
            let strikes = physics.blade_strikes(world.spawned(), on);
            // Not the original's, for diagnosis (`Physics::loose_joints`).
            let mut loose = if unstick_due { physics.unstick_joints() } else { Vec::new() };
            if check_joints {
                loose.extend(physics.loose_joints(world.spawned()));
            }
            (collisions, strikes, loose)
        };
        let shown = loose.len().min(8);
        for line in loose.iter().take(shown) {
            self.info(format!("loose joint: {line}"));
        }
        if loose.len() > shown {
            self.info(format!("loose joint: and {} more", loose.len() - shown));
        }
        let mut i = 0;
        while i < collisions.len() {
            let end = collisions[i..].iter().position(|c| c.pair != collisions[i].pair).map_or(collisions.len(), |n| i + n);
            let pair = &collisions[i..end];
            // Both sides are worked out before either is applied.
            let sides: Vec<_> = pair.iter().filter_map(|c| self.contact_place(&c.at).map(|p| (c, p))).collect();
            let mut flags = [None; 2];
            for (c, p) in &sides {
                flags[c.side & 1] = Some(p.burns);
            }
            let met: Vec<u32> = pair.iter().map(|c| c.at.vehicle_id).collect();
            // Not the original's: a touch (no damage, only the other side
            // burning) between two bodies of one vehicle - parts on pivots
            // that rest against each other while it burns - is told at most
            // every `touch_every()` ticks for that pair of bodies, not
            // every tick: each is an event 52 every client applies.
            if met.len() == 2 && met[0] == met[1] && matches!(pair[0].met, crate::physics::Met::Light) {
                let every = touch_every();
                if every > 1 {
                    let ends = |k: usize| pair[k].at.bodies.first().copied().unwrap_or(u32::MAX);
                    let key = (met[0], ends(0).min(ends(1)), ends(0).max(ends(1)));
                    let now = self.network_tick;
                    match self.touches.get(&key) {
                        Some(&last) if now.wrapping_sub(last) < every => {
                            i = end;
                            continue;
                        }
                        _ => {
                            self.touches.insert(key, now);
                        }
                    }
                }
            }
            for (side, amount, flag) in crate::physics::pair_contacts(pair[0].met, flags) {
                if let Some((c, p)) = sides.iter().find(|(c, _)| c.side == side) {
                    self.contact_with(p, c.at.vehicle_id, amount, flag);
                    let (a, b) = (met[0], met.get(1).copied().unwrap_or(0));
                    *self.contact_tally.entry((a.min(b), a.max(b))).or_default() += 1;
                }
            }
            i = end;
        }
        if self.touches.len() > 4096 {
            let now = self.network_tick;
            self.touches.retain(|_, last| now.wrapping_sub(*last) < 600);
        }
        self.flush_damaged();
        self.report_contacts();
        for strike in strikes {
            self.contact_vehicle(VehicleContact {
                kind: sw_core::damage::CONTACT_STRIKES_BLADE,
                vehicle_id: strike.vehicle_id,
                body: strike.body,
                position: strike.position,
                normal: strike.normal,
                amount: strike.amount,
                flag: false,
                radius: strike.radius,
            });
        }
    }

    /// Not the original's: every 5 s, when collisions made more than 100
    /// events 52 since the last report - each of which every client applies
    /// to its copy - which pairs of vehicles made them, the most first
    /// (`0` is the ground or anything not a vehicle).
    fn report_contacts(&mut self) {
        self.contact_ticks += 1;
        if self.contact_ticks < 300 {
            return;
        }
        self.contact_ticks = 0;
        let total: u32 = self.contact_tally.values().sum();
        if total > 100 {
            let mut pairs: Vec<((u32, u32), u32)> = self.contact_tally.iter().map(|(k, v)| (*k, *v)).collect();
            pairs.sort_by_key(|p| std::cmp::Reverse(p.1));
            let name = |id: u32| -> String {
                if id == 0 {
                    return "ground".to_owned();
                }
                self.world.as_ref().and_then(|w| w.record(id)).map_or_else(|| format!("{id}"), |v| format!("{id} {:?}", v.name.chars().take(24).collect::<String>()))
            };
            let shown: Vec<String> = pairs
                .iter()
                .take(6)
                .map(|((a, b), n)| if a == b { format!("{n} within vehicle {}", name(*a)) } else { format!("{n} between {} and {}", name(*a), name(*b)) })
                .collect();
            self.info(format!("contacts: {total} event(s) 52 from collisions in 5 s, {} pair(s): {}", pairs.len(), shown.join("; ")));
        }
        self.contact_tally.clear();
    }

    /// A contact of kind 0 where a vehicle was met (its grid, metres), of
    /// `amount`, with the radius `min(amount / 2000, 4)`, no normal and no
    /// flag: told to everybody (event 52) and taken by the server's copy.
    /// The body of the document is, of the bodies the piece met holds,
    /// the first with a component at the voxel met, else the piece's
    /// first [I]: the original's rigid bodies are the document's bodies,
    /// each met on its own.
    fn contact_at(&mut self, hit: &crate::physics::VehicleHit, amount: f32) {
        if let Some(place) = self.contact_place(hit) {
            self.contact_with(&place, hit.vehicle_id, amount, false);
        }
    }

    /// Where a vehicle was met: the body of the document, the point in its
    /// space, and whether a cell within one of it burns
    /// (`sub_1403A53C0`).
    fn contact_place(&self, hit: &crate::physics::VehicleHit) -> Option<ContactPlace> {
        let vehicle = self.world.as_ref()?.spawned().iter().find(|v| v.id == hit.vehicle_id)?;
        let grid = hit.grid.map(|v| v as f32);
        let voxel = sw_core::damage::voxel(grid);
        let found = vehicle.logic.as_ref().and_then(|logic| hit.bodies.iter().copied().find(|&b| logic.damage().component_at(b, voxel).is_some()));
        let body = found.or(hit.bodies.first().copied())?;
        let centre = vehicle.definition.centres.get(body as usize)?;
        let position = [grid[0] - centre[0], grid[1] - centre[1], grid[2] - centre[2]];
        let burns = vehicle.logic.as_ref().is_some_and(|logic| logic.fire_near(body, grid));
        Some(ContactPlace { body, position, burns })
    }

    /// A contact of kind 0 of `amount` there, radius `min(amount / 2000,
    /// 4)`, no normal: told to everybody and taken by the server's copy.
    fn contact_with(&mut self, place: &ContactPlace, vehicle_id: u32, amount: f32, flag: bool) {
        let contact = VehicleContact {
            kind: sw_core::damage::CONTACT_DAMAGES,
            vehicle_id,
            body: place.body,
            position: place.position,
            normal: [0.0; 3],
            amount,
            flag,
            radius: sw_core::damage::radius_of(amount),
        };
        self.contact_vehicle(contact);
    }

    /// `server.addDamage` (the host's vt+512, `sub_1405AFE10`): the vehicle
    /// with the id, loaded; of its bodies in their order, the first with a
    /// component at the voxel. Below 0 a repair of the server's own copy
    /// alone by `(int)|amount|` within `radius` of that component
    /// (`sub_1403B14C0`, no event); else a contact of kind 0 on the world's
    /// list (`scene+320`): the amount, the radius, the voxel's centre in
    /// the body's space, no normal, no flag - event 52 to everybody at the
    /// end of the world step, here at once. Whether a component was found.
    pub(crate) fn add_damage(&mut self, vehicle_id: u32, amount: f32, radius: f32, voxel: [i32; 3]) -> bool {
        let Some(vehicle) = self.world.as_mut().and_then(|w| w.spawned_mut().iter_mut().find(|v| v.id == vehicle_id)) else { return false };
        let Some(logic) = vehicle.logic.as_mut() else { return false };
        let bodies = vehicle.definition.bodies.len() as u32;
        let Some(body) = (0..bodies).find(|&b| logic.damage().component_at(b, voxel).is_some()) else { return false };
        if amount < 0.0 {
            let mut changed = Vec::new();
            logic.repair_damage(body, voxel, amount.abs() as i32, radius, &mut changed);
            self.vehicle_damaged(vehicle_id, changed);
            return true;
        }
        let Some(centre) = vehicle.definition.centres.get(body as usize) else { return false };
        let position = [0, 1, 2].map(|i| voxel[i] as f32 * 0.25 - centre[i]);
        let contact = VehicleContact { kind: sw_core::damage::CONTACT_DAMAGES, vehicle_id, body, position, normal: [0.0; 3], amount, flag: false, radius };
        self.contact_vehicle(contact);
        true
    }

    /// `server.spawnExplosion` (the host's vt+392, `sub_1405A4D30` ->
    /// `sub_14021B4A0`): a record on the scene's list of blasts
    /// (`scene+20080`: the place, the magnitude, 1.0, 1 tick), which the
    /// world step tells everybody (0x1404F637E..0x1404F64F0): an EMP of one
    /// tick within 0.5 to 1 m (event 116), then, when the magnitude is
    /// above 0, the explosion (event 117, size 1.0). Both reach the
    /// server's own copy: the EMP (`weapons::emp_own_copy`) and the
    /// explosion, whose record makes an impact of ammunition 14 and
    /// energy `3 * min(magnitude, 10)` in its first tick
    /// ([`Sessions::explode`]) - so it damages vehicles and characters.
    pub(crate) fn spawn_explosion(&mut self, at: [f64; 3], magnitude: f32) {
        self.tell_everyone_item(&SpawnEmp { position: at, ticks: 1, inner: 0.5, outer: 1.0 }.to_item());
        self.emp_own_copy(at, 1, 0.5, 1.0);
        if magnitude > 0.0 {
            self.tell_everyone_item(&SpawnExplosion { position: at, magnitude, size: 1.0 }.to_item());
            self.explode(at, magnitude, 1.0);
        }
    }

    /// Event 117 (and a meteor's fall, event 114) on the server's own peer
    /// (`sub_1405FAC80` -> `sub_14049DEB0`): a record on the scene's list
    /// of explosions, with one `rand()` for its sounds; the sight and
    /// sound records beside it (`sub_14021B580`, `X+762184`) only show.
    /// Worked from the next world tick ([`Sessions::blast_step`]); the
    /// original's own peer takes the event after the world step that
    /// sent it [I].
    pub(crate) fn explode(&mut self, at: [f64; 3], magnitude: f32, size: f32) {
        self.blasts.spawn(at, magnitude, size, sw_core::fish::crt_rand);
    }

    /// The explosions' tick (`sub_14049E060`, world step 0x1404F46E7):
    /// each record's impact in its first tick, which the weapons' step
    /// of the same tick works as a shell's (`sub_14049EB80`); the shell's
    /// pushes on the characters and loose objects it passes.
    pub(super) fn blast_step(&mut self) {
        if self.blasts.list.is_empty() {
            return;
        }
        let mut bodies = Vec::new();
        if let Some(physics) = self.physics.as_ref() {
            physics.shock_bodies(&mut bodies);
        }
        let mut pushes = Vec::new();
        self.blasts.step(&bodies, &mut self.projectiles, &mut pushes);
        self.shells_among_trees();
        if let Some(physics) = self.physics.as_mut() {
            for p in pushes {
                physics.shake(p.key, p.force);
            }
        }
    }

    /// The explosions' shells on the trees, while below 20 m a magnitude
    /// (`sub_1404F2320` -> `sub_1404BD3B0`).
    fn shells_among_trees(&mut self) {
        let Some(physics) = self.physics.as_mut() else { return };
        let mut fell = Vec::new();
        for b in self.blasts.list.iter().filter(|b| b.magnitude * 20.0 > b.radius) {
            fell.extend(physics.blast_trees(b.position, b.radius, b.magnitude));
        }
        for item in fell.iter().filter_map(|event| event.to_item().ok()) {
            self.tell_everyone_item(&item);
        }
    }

    /// The logic of a vehicle with a body `body`, and that body's centre of
    /// mass in its grid.
    fn vehicle_damage_of(&mut self, vehicle_id: u32, body: u32) -> Option<(&mut sw_core::logic::Logic, [f32; 3])> {
        let vehicle = self.world.as_mut()?.spawned_mut().iter_mut().find(|v| v.id == vehicle_id)?;
        let centre = *vehicle.definition.centres.get(body as usize)?;
        Some((vehicle.logic.as_mut()?, centre))
    }

    /// The blocks of the vehicles damaged since the last flush written,
    /// each once ([`Sessions::vehicle_damaged`]).
    pub(super) fn flush_damaged(&mut self) {
        if self.damaged_blocks.is_empty() {
            return;
        }
        let ids = std::mem::take(&mut self.damaged_blocks);
        if let Some(world) = self.world.as_mut() {
            for vehicle in world.spawned_mut().iter_mut().filter(|v| ids.contains(&v.id)) {
                vehicle.write_state();
            }
        }
    }

    /// What follows a change of a vehicle's damage: its state is written
    /// again, and the addons are told of each component.
    pub(super) fn vehicle_damaged(&mut self, vehicle_id: u32, changed: Vec<Changed>) {
        if changed.is_empty() {
            return;
        }
        // The block takes the damage at the end of the batch it came in
        // (`flush_damaged`: once a vehicle, not once an event - a blast of
        // 11 340 warheads is 56 700 events on one vehicle of 11 610
        // components, each writing its whole block, which held the tick for
        // good); the scheduler tells it with the vehicle's next state
        // (`crate::sparse`), which writes it again.
        if !self.damaged_blocks.contains(&vehicle_id) {
            self.damaged_blocks.push(vehicle_id);
        }
        // Only when an addon has the callback: the original calls each at
        // once, here they wait in a line, and a blast of thousands of
        // warheads changes millions of components - gigabytes of calls of
        // nothing, waiting for hours.
        if !self.addons_handle("onVehicleDamaged") {
            return;
        }
        // `sub_1405A3C50` tells the addons nothing of an amount of 0.
        for c in changed.into_iter().filter(|c| c.amount != 0) {
            self.addon_event(
                "onVehicleDamaged",
                vec![
                    Arg::Int(i64::from(vehicle_id)),
                    Arg::Num(f64::from(c.amount)),
                    Arg::Num(f64::from(c.voxel[0])),
                    Arg::Num(f64::from(c.voxel[1])),
                    Arg::Num(f64::from(c.voxel[2])),
                    Arg::Int(i64::from(c.body)),
                ],
            );
        }
    }
}

/// A position in a body's space (from its centre of mass) in the body's
/// grid: the original adds the body's offset `body+1824..+1832`.
fn grid(position: [f32; 3], centre: [f32; 3]) -> [f32; 3] {
    [position[0] + centre[0], position[1] + centre[1], position[2] + centre[2]]
}

/// How often (ticks) a touch between two bodies of one vehicle is told to
/// the clients ([`Sessions::collision_damage`]): `SW_TOUCH_EVERY`, 10 by
/// default; 0 or 1 every tick, as the original.
fn touch_every() -> u32 {
    static EVERY: std::sync::OnceLock<u32> = std::sync::OnceLock::new();
    *EVERY.get_or_init(|| std::env::var("SW_TOUCH_EVERY").ok().and_then(|v| v.parse().ok()).unwrap_or(10))
}
