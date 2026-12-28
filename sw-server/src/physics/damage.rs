//! What the damage of vehicles asks of the world
//! (`reference/notes/damage_weapons.md`): which vehicle a ray meets, and
//! where in its grid.

use super::{Physics, Vehicle};
use sw_core::space::BodyId;

/// A vehicle a ray met: its id, the bodies of its document that the piece
/// hit holds (in their order), and where the ray met it in the vehicle's
/// grid (metres).
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct VehicleHit {
    pub vehicle_id: u32,
    pub bodies: Vec<u32>,
    pub grid: [f64; 3],
}

/// `v` turned back by the rotation `q` (x, y, z, w): from the world into
/// the body's frame.
fn unturn(q: [f32; 4], v: [f64; 3]) -> [f64; 3] {
    let [x, y, z, w] = q.map(f64::from);
    // The conjugate's rotation: t = 2 (-q.xyz x v), v + w t + (-q.xyz) x t.
    let (qx, qy, qz) = (-x, -y, -z);
    let t = [2.0 * (qy * v[2] - qz * v[1]), 2.0 * (qz * v[0] - qx * v[2]), 2.0 * (qx * v[1] - qy * v[0])];
    [
        v[0] + w * t[0] + (qy * t[2] - qz * t[1]),
        v[1] + w * t[1] + (qz * t[0] - qx * t[2]),
        v[2] + w * t[2] + (qx * t[1] - qy * t[0]),
    ]
}

/// How many ticks each vehicle has been in the world: the original makes
/// no collision damage to a vehicle before 300 have passed
/// (`sub_14054C180` of v1.15.33: `L+384 > 300`). Counted from when its
/// bodies are made (`sub_140421620` writes 0, `sub_140422860` counts): a
/// vehicle teleported is made anew. Measured on the original with a
/// vehicle of 22.5 t: landing at about 26 m/s some
/// 240 ticks after a `setVehiclePos` had it move again told nobody
/// anything, at about 31 m/s some 340 ticks after one it did.
pub(crate) type Ages = sw_core::hash::HashMap<u32, u32>;

/// The ticks after which a vehicle's collisions damage it.
pub(crate) const QUIET_TICKS: u32 = 300;

/// Not the original's: how many ticks two pieces of one vehicle that no
/// joint joins directly may hit each other hard, with gaps of at most
/// `STUCK_GAP` ticks, before they stop meeting (`SW_STUCK_TICKS`, default
/// 30; 0 is off). Parts a blast drove into their own hull grind there every
/// tick: each hit damages both (an event 52 to every client), the grid is
/// rebuilt, the solver fights the overlap - the server and the clients lag.
fn stuck_ticks() -> u32 {
    static V: std::sync::OnceLock<u32> = std::sync::OnceLock::new();
    *V.get_or_init(|| std::env::var("SW_STUCK_TICKS").ok().and_then(|v| v.parse().ok()).unwrap_or(30))
}
const STUCK_GAP: u32 = 10;
/// The pairs of pieces hitting each other: (vehicle, piece, piece) -> (ticks
/// with a hit, the last of them).
static STUCK: std::sync::Mutex<Option<std::collections::HashMap<(u32, usize, usize), (u32, u32)>>> = std::sync::Mutex::new(None);
static STUCK_TICK: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
/// A contact point counts above this impulse (N s) (`sub_1404F70F0`).
pub(crate) const HARD_IMPULSE: f64 = 500.0;
/// The change of speed (m/s) a contact must give a body before it is
/// kept (`sub_1404F70F0`, 0.1) and before it damages (`sub_1404F8940`, 5.0,
/// `dword_1409ADD38`); what is above the second, times the lighter mass,
/// is the damage.
pub(crate) const KEPT_CHANGE: f32 = 0.1;
pub(crate) const DAMAGING_CHANGE: f32 = 5.0;
/// The bound on the inverse mass the change of speed is worked out with
/// (`dword_1409AD2A8`, 0.001).
pub(crate) const INVERSE_MASS_BOUND: f32 = 0.001;

/// What a pair of things that met hard does to each side that is a body
/// of a vehicle (`sub_1404F70F0` -> `sub_1404F8940` -> `sub_1404F7A90`):
/// the amount of a contact of kind 0, for each side `None` when it does
/// nothing. `inverse_mass` is each side's (`obj+12`), `impulse` the
/// strongest point's of the pair in that sub-step.
pub(crate) fn collision_amounts(impulse: f64, inverse_mass: [f64; 2]) -> Option<f32> {
    let inv = inverse_mass.map(|v| v as f32);
    let mass = inv.map(|v| if v > 0.0 { 1.0 / v } else { 0.0 });
    let bound = INVERSE_MASS_BOUND.min(inv[0].max(inv[1]));
    // Kept (the callback, in double, stored as a float).
    let change = (f64::from(bound) * impulse) as f32;
    if !(impulse > HARD_IMPULSE && change > KEPT_CHANGE && change > DAMAGING_CHANGE) {
        return None;
    }
    let mut lighter = mass[0].min(mass[1]);
    if lighter == 0.0 {
        lighter = mass[0].max(mass[1]);
    }
    let over = bound * (impulse as f32) - DAMAGING_CHANGE;
    (over > 0.0).then_some(over * lighter)
}

/// What a pair damages the side that is blades by (`sub_14054D030` of
/// v1.15.33: `a2[4] * 0.0099999998 - 5.0`, times the lighter mass in
/// `sub_14054BFD0`); not above 0 for one that does not. Measured on the
/// original too: `struck::a_blade_takes_what_the_originals_does`.
pub(crate) fn blade_amount(impulse: f32, lighter: f32) -> f32 {
    (impulse * 0.01 - 5.0) * lighter
}

/// What the original makes of a pair that met with more than 500 N s
/// (`sub_1404F70F0` keeps it when its change of speed
/// `min(0.001, max(1/m)) * J` is above 0.1; `sub_1404F8940` takes it as
/// hard above 5, else as light).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Met {
    /// It damages each side that is a body of a vehicle by the amount
    /// (`sub_1404F7A90`).
    Hard(f32),
    /// A touch (`sub_1404F7E00`): a contact of amount 0 on a side whose
    /// other side burns where it was met.
    Light,
}

/// [`Met`] of a pair, `None` when the original keeps no record of it
/// (or, hard, no side could be damaged: `sub_1404F7A90` wants an amount
/// above 0).
pub(crate) fn contact_met(impulse: f64, inverse_mass: [f64; 2]) -> Option<Met> {
    let inv = inverse_mass.map(|v| v as f32);
    let bound = INVERSE_MASS_BOUND.min(inv[0].max(inv[1]));
    let change = (f64::from(bound) * impulse) as f32;
    if !(impulse > HARD_IMPULSE && change > KEPT_CHANGE) {
        return None;
    }
    if !(change > DAMAGING_CHANGE) {
        return Some(Met::Light);
    }
    collision_amounts(impulse, inverse_mass).map(Met::Hard)
}

/// The contacts a pair gives (`sub_1404F8940`): `burns` holds, for each
/// side that is a body of a vehicle that can be damaged, whether it
/// burns within a cell of where it was met (`sub_1403A53C0`), `None` for
/// a side that is not. Each contact: its side, amount and flag (`+44`, the
/// other side burns), the first side's first. A hard pair damages every
/// such side; a light one gives a side a contact of amount 0 only when the
/// other side burns (the first's only when the second burns,
/// 0x1404F8D57: `if (!flagA) okB = 0; if (flagB) push A`).
pub(crate) fn pair_contacts(met: Met, burns: [Option<bool>; 2]) -> Vec<(usize, f32, bool)> {
    let flag = |side: usize| burns[side].unwrap_or(false);
    let mut out = Vec::new();
    for side in 0..2 {
        if burns[side].is_none() {
            continue;
        }
        let other = flag(1 - side);
        match met {
            Met::Hard(amount) => out.push((side, amount, other)),
            Met::Light if other => out.push((side, 0.0, true)),
            Met::Light => {}
        }
    }
    out
}

/// The blades of a vehicle's rotor or water propeller by its place in the
/// drive's list, with its body of the document.
fn blades_of(vehicle: &Vehicle, is_rotor: bool, index: usize) -> Option<(u32, sw_core::flight::rotor::RotorBlades)> {
    let drive = vehicle.logic.as_ref()?.drive();
    if is_rotor {
        let rotor = drive.rotors.get(index)?;
        Some((rotor.body, rotor.blades?))
    } else {
        let propeller = drive.propellers.get(index)?;
        Some((propeller.body, propeller.blades?))
    }
}

/// A hard contact from a class-2 blade body. The local point on the
/// blade body is event 52's `normal` field; its component hub is the event
/// position, relative to that document body's centre of mass.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct BladeStrike {
    pub vehicle_id: u32,
    pub body: u32,
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub amount: f32,
    pub radius: f32,
}

/// A vehicle's body that met something with more than 500 N s, old
/// enough to be damaged: one side of a pair.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Collision {
    pub at: VehicleHit,
    /// The damage (`Met::Hard`), or a touch (`Met::Light`).
    pub met: Met,
    /// The pair's place in the step's list, and this side's (0 the first
    /// object, 1 the second): the sides of a pair come one after the
    /// other, the first first.
    pub pair: usize,
    pub side: usize,
}

impl Physics {
    /// How many ticks a vehicle has been in the world.
    pub(crate) fn age(&self, vehicle: u32) -> u32 {
        self.ages.get(&vehicle).copied().unwrap_or(0)
    }

    /// Sets that: 0 for one whose bodies are made anew.
    pub(crate) fn set_age(&mut self, vehicle: u32, ticks: u32) {
        if ticks == 0 {
            self.ages.remove(&vehicle);
        } else {
            self.ages.insert(vehicle, ticks);
        }
    }

    /// The collisions of the last step that damage vehicles, as the
    /// original's contact callback finds them after each sub-step
    /// (`sub_1404F70F0`, host only): every pair of things whose strongest
    /// point pushed with more than 500 N s, when one of them is a body of
    /// a vehicle and the change of speed `min(0.001, max(1/m)) * J` is
    /// above 5 m/s, gives that body `(change - 5) * m`, `m` the lighter
    /// mass (the other's when one does not move), at the point met moved
    /// 0.05 m into it. None without `vehicle_damage` (settings+74), none in
    /// a vehicle's first 300 ticks. Each vehicle's ticks are counted here,
    /// one a call.
    ///
    /// A pair is passed over when the first object's list at `obj+280`
    /// (count `+296`, 0x1404F725A..0x1404F72A4) has a record whose first or
    /// second pointer is the other object: the constraints the object takes
    /// part in [I], so two pieces a joint joins; here the pairs of
    /// `Body::links`. Pieces of one vehicle that no joint joins directly
    /// damage each other.
    ///
    /// A part's own object that carries its body's record - a wheel's ball
    /// or disc, a ski, a door's leaf, a pressure plate's sphere - counts as
    /// that body, at the point met put into the body's grid
    /// (`sub_14054C180` of v1.15.33 looks at the record only); against the
    /// piece it hangs on it is passed over, their joint being on the list.
    ///
    /// Class-2 blade bodies are emitted separately by [`Physics::blade_strikes`]
    /// as kind-1 contacts.
    ///
    /// A pair whose change of speed is above 0.1 but not above 5 is a
    /// light contact (`sub_1404F7E00`): each side that is a body of a
    /// vehicle old enough is given with [`Met::Light`]; the session keeps
    /// it only when the other side burns where it was met
    /// (`sub_1403A53C0`, 0x1404F8CFC..0x1404F8D0A). These pairs are among
    /// the hard ones (the callback keeps no point of 500 N s or less), so
    /// the physics needs nothing more for them.
    pub(crate) fn collisions(&mut self, vehicle_damage: bool) -> Vec<Collision> {
        let ages = &mut self.ages;
        ages.retain(|id, _| self.bodies.iter().any(|b| b.vehicle == *id));
        for b in &self.bodies {
            let age = ages.entry(b.vehicle).or_insert(0);
            *age = age.saturating_add(1);
        }
        if !vehicle_damage {
            return Vec::new();
        }
        let mut out = Vec::new();
        let tick = STUCK_TICK.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let stuck_after = stuck_ticks();
        let mut unmet = Vec::new();
        let mut guard = STUCK.lock().unwrap_or_else(|e| e.into_inner());
        let stuck = guard.get_or_insert_with(Default::default);
        for (pair, c) in self.space.hard_contacts().into_iter().enumerate() {
            let pieces = c.bodies.map(|id| id.and_then(|id| self.rigid.iter().copied().find(|&(at, piece)| self.bodies[at].pieces[piece].id == id)));
            if let [Some((a, pa)), Some((b, pb))] = pieces {
                if a == b && self.bodies[a].links.iter().any(|l| *l == [pa, pb] || *l == [pb, pa]) {
                    continue;
                }
                // Not the original's: two pieces of one vehicle hitting
                // each other hard tick after tick are stuck in each other.
                if a == b && pa != pb && stuck_after > 0 && matches!(contact_met(c.impulse, c.inverse_mass), Some(Met::Hard(_))) {
                    let key = (self.bodies[a].vehicle, pa.min(pb), pa.max(pb));
                    let e = stuck.entry(key).or_insert((0, tick));
                    if tick.wrapping_sub(e.1) > STUCK_GAP {
                        *e = (0, tick);
                    }
                    if e.0 == 0 || e.1 != tick {
                        e.0 += 1;
                        e.1 = tick;
                    }
                    if e.0 >= stuck_after {
                        stuck.remove(&key);
                        unmet.push((key, self.bodies[a].pieces[pa].id, self.bodies[a].pieces[pb].id));
                        continue;
                    }
                }
            }
            let Some(met) = contact_met(c.impulse, c.inverse_mass) else { continue };
            // The parts' objects. A light touch of the ground tells
            // nobody anything, and a heavy vehicle's wheels give one every
            // tick: not looked up.
            let mut owners = [None; 2];
            if pieces.iter().any(Option::is_none) && (matches!(met, Met::Hard(_)) || c.bodies.iter().all(Option::is_some)) {
                for side in 0..2 {
                    if let (None, Some(id)) = (pieces[side], c.bodies[side]) {
                        owners[side] = self.owner_of_part(id).map(|(at, body)| (at, body, id));
                    }
                }
                let hangs_on = |part: Option<(usize, u32, _)>, piece: Option<(usize, usize)>| {
                    part.zip(piece).is_some_and(|((a, body, _), (b, piece))| a == b && self.bodies[a].piece_of.get(body as usize) == Some(&piece))
                };
                if hangs_on(owners[0], pieces[1]) || hangs_on(owners[1], pieces[0]) {
                    continue;
                }
            }
            for (side, found) in pieces.iter().enumerate() {
                let Some(at) = found.map(|(at, _)| at).or(owners[side].map(|(at, ..)| at)) else { continue };
                let body = &self.bodies[at];
                if self.ages.get(&body.vehicle).copied().unwrap_or(0) <= QUIET_TICKS {
                    continue;
                }
                if let Some((_, document, id)) = owners[side] {
                    let Some(&piece) = body.piece_of.get(document as usize) else { continue };
                    let point = self.space.frame(id).map(|f| {
                        let turned = super::weapons::turn(f.rotation, c.local[side]);
                        [0, 1, 2].map(|i| f.centre[i] + turned[i])
                    });
                    let Some(grid) = point.and_then(|point| self.grid_of(at, piece, point)) else { continue };
                    out.push(Collision { at: VehicleHit { vehicle_id: body.vehicle, bodies: vec![document], grid }, met, pair, side });
                    continue;
                }
                let Some((_, piece)) = *found else { continue };
                let p = &body.pieces[piece];
                let grid = [0, 1, 2].map(|i| c.local[side][i] + p.centre[i]);
                let bodies = body.piece_of.iter().enumerate().filter(|&(_, &k)| k == piece).map(|(b, _)| b as u32).collect();
                out.push(Collision { at: VehicleHit { vehicle_id: body.vehicle, bodies, grid }, met, pair, side });
            }
        }
        if stuck.len() > 4096 {
            stuck.retain(|_, e| tick.wrapping_sub(e.1) <= STUCK_GAP);
        }
        drop(guard);
        for ((vehicle, pa, pb), ia, ib) in unmet {
            self.space.ignore_pair(ia, ib);
            self.notes.push((false, format!("vehicle {vehicle}: pieces {pa} and {pb} hit each other for {stuck_after} ticks, stuck in each other: they no longer meet")));
        }
        out
    }

    /// The kind-1 event-52 contacts from class-2's blade bodies
    /// (`sub_14054B7E0` -> `sub_14054BFD0` of v1.15.33). `collisions` must
    /// have advanced `ages` for this tick first. The original uses the
    /// blade-side local contact point, [`blade_amount`], and the rotor
    /// component's hub as the event position.
    pub(crate) fn blade_strikes(&self, vehicles: &[Vehicle], vehicle_damage: bool) -> Vec<BladeStrike> {
        if !vehicle_damage {
            return Vec::new();
        }
        let blades: Vec<_> = self.bodies.iter().flat_map(|owner| owner.parts.blade_bodies().map(move |(is_rotor, index, id)| (id, owner, is_rotor, index))).collect();
        if blades.is_empty() {
            return Vec::new();
        }
        let contacts = self.space.hard_contacts();
        let mut out = Vec::new();
        for contact in contacts {
            // A pair with a blade is kept by its impulse alone, above 500
            // N s (`sub_14054B7E0` of v1.15.33: the test of the change of
            // speed is the other branch's, and 6 m/s are written into its
            // record, so `sub_14054D030` takes it as hard). Its amount goes
            // by `0.01 * J - 5`, which is above 0 for each of them.
            let inv = contact.inverse_mass.map(|v| v as f32);
            let mass = inv.map(|v| if v > 0.0 { 1.0 / v } else { 0.0 });
            let mut lighter = mass[0].min(mass[1]);
            if lighter == 0.0 {
                lighter = mass[0].max(mass[1]);
            }
            let amount = blade_amount(contact.impulse as f32, lighter);
            if !(amount > 0.0 && amount.is_finite()) {
                continue;
            }
            for side in 0..2 {
                let Some(id) = contact.bodies[side] else { continue };
                let Some(&(_, owner, is_rotor, index)) = blades.iter().find(|(blade, ..)| *blade == id) else { continue };
                if self.ages.get(&owner.vehicle).copied().unwrap_or(0) <= QUIET_TICKS {
                    continue;
                }
                let Some(vehicle) = vehicles.iter().find(|vehicle| vehicle.id == owner.vehicle) else { continue };
                // `sub_14054BFD0`: none for an invulnerable one.
                if vehicle.record.invulnerable {
                    continue;
                }
                let Some((body, blades)) = blades_of(vehicle, is_rotor, index) else { continue };
                let Some(centre) = vehicle.definition.centres.get(body as usize) else { continue };
                // The piece they hang on is passed over, as in
                // [`Physics::collisions`].
                let hull = owner.piece_of.get(body as usize).and_then(|&p| owner.pieces.get(p)).map(|p| p.id);
                if hull.is_some() && contact.bodies[1 - side] == hull {
                    continue;
                }
                // HardContact points are in this port's piece-oriented body
                // frame; event 52 carries the type-5 component's local frame.
                let local = contact.local[side].map(|v| v as f32);
                let dot = |axis: [f32; 3]| local[0] * axis[0] + local[1] * axis[1] + local[2] * axis[2];
                out.push(BladeStrike {
                    vehicle_id: owner.vehicle,
                    body,
                    // The component's cell from the centre of mass.
                    position: [0, 1, 2].map(|i| blades.hub[i] - centre[i]),
                    normal: [dot(blades.x), dot(blades.axis), dot(blades.z)],
                    amount,
                    radius: (amount / 2000.0).min(4.0),
                });
            }
        }
        out
    }

    /// The rotor or propeller whose blades a physics object is: the
    /// vehicle and the body of the document.
    pub(crate) fn owner_of_blades(&self, vehicles: &[Vehicle], id: BodyId) -> Option<(u32, u32)> {
        let (owner, is_rotor, index) = self.bodies.iter().find_map(|b| b.parts.blade_bodies().find(|&(_, _, part)| part == id).map(|(r, i, _)| (b.vehicle, r, i)))?;
        let vehicle = vehicles.iter().find(|v| v.id == owner)?;
        Some((owner, blades_of(vehicle, is_rotor, index)?.0))
    }

    /// A world point in the frame of the blades' body `key` names
    /// ([`BodyId::key`]), as event 52 of kind 1 wants it.
    pub(crate) fn blade_local(&self, vehicles: &[Vehicle], vehicle: u32, key: u64, point: [f64; 3]) -> Option<[f32; 3]> {
        let owner = self.bodies.iter().find(|b| b.vehicle == vehicle)?;
        let (is_rotor, index, id) = owner.parts.blade_bodies().find(|(_, _, id)| id.key() == key)?;
        let (_, blades) = blades_of(vehicles.iter().find(|v| v.id == vehicle)?, is_rotor, index)?;
        let f = self.space.frame(id)?;
        let local = unturn(f.rotation, [0, 1, 2].map(|i| point[i] - f.centre[i])).map(|v| v as f32);
        let dot = |axis: [f32; 3]| local[0] * axis[0] + local[1] * axis[1] + local[2] * axis[2];
        Some([dot(blades.x), dot(blades.axis), dot(blades.z)])
    }

    /// The first thing a ray from `from` to `to` meets, when that is a
    /// vehicle (`sub_1400F4A50`, Bullet's closest-ray callback, as request
    /// 99 casts it): the ground, the sea floor or nothing is `None`. A ray
    /// of no length meets nothing, as in the original.
    pub(crate) fn ray_at_vehicle(&self, from: [f64; 3], to: [f64; 3]) -> Option<VehicleHit> {
        let along = [to[0] - from[0], to[1] - from[1], to[2] - from[2]];
        let length = (along[0] * along[0] + along[1] * along[1] + along[2] * along[2]).sqrt();
        if !(length > 0.0) {
            return None;
        }
        let hit = self.space.cast_ray(from, along, length, None)?;
        let point = [0, 1, 2].map(|i| from[i] + along[i] / length * hit.distance);
        self.vehicle_hit(hit.body?, point)
    }

    /// The first thing a drop of a spray meets on its way (v1.15.33
    /// `sub_1401053D0`, group 127, mask 255), and the vehicle's body where
    /// that is one.
    pub(crate) fn spray_ray(&self, from: [f64; 3], to: [f64; 3]) -> Option<sw_core::spray::Met<VehicleHit>> {
        let (at, body) = if self.space.is_bullet() {
            let hits = self.space.ray_all(from, to, 127, 255);
            let first = hits.into_iter().min_by(|a, b| a.fraction.total_cmp(&b.fraction))?;
            (first.point, first.body)
        } else {
            let along = [to[0] - from[0], to[1] - from[1], to[2] - from[2]];
            let length = (along[0] * along[0] + along[1] * along[1] + along[2] * along[2]).sqrt();
            let hit = self.space.cast_ray(from, along, length, None)?;
            ([0, 1, 2].map(|i| from[i] + along[i] / length * hit.distance), hit.body)
        };
        Some(sw_core::spray::Met { at, on: body.and_then(|id| self.vehicle_hit(id, at)) })
    }

    /// The vehicle a body of the world is a piece of, and where a point of
    /// it is in the vehicle's grid.
    fn vehicle_hit(&self, id: sw_core::space::BodyId, point: [f64; 3]) -> Option<VehicleHit> {
        let (at, piece) = self.rigid.iter().copied().find(|&(at, piece)| self.bodies[at].pieces[piece].id == id)?;
        let body = &self.bodies[at];
        let p = &body.pieces[piece];
        let f = self.space.frame(p.id)?;
        let local = unturn(f.rotation, [0, 1, 2].map(|i| point[i] - f.centre[i]));
        let grid = [0, 1, 2].map(|i| local[i] + p.centre[i]);
        let bodies = body.piece_of.iter().enumerate().filter(|&(_, &k)| k == piece).map(|(b, _)| b as u32).collect();
        Some(VehicleHit { vehicle_id: body.vehicle, bodies, grid })
    }
}

#[cfg(test)]
mod tests {
    use super::super::Physics;
    use super::{collision_amounts, contact_met, pair_contacts, unturn, Met, QUIET_TICKS};
    use crate::vehicle::{Definition, Vehicle};
    use sw_core::definition::{Catalog, ComponentDefinition, Voxel};
    use sw_proto::Transform;

    /// The worked examples of `damage_weapons.md` 1.4: against the ground
    /// (which does not move), the vehicle's own mass counts.
    #[test]
    fn a_collision_damages_by_the_change_of_speed_above_five() {
        let near = |got: Option<f32>, want: f32| assert!(got.is_some_and(|g| (g - want).abs() < 0.1), "{got:?}, not {want}");
        // 2000 kg at 20000 N s: 10 m/s, (10 - 5) * 2000.
        near(collision_amounts(20000.0, [1.0 / 2000.0, 0.0]), 10000.0);
        near(collision_amounts(12000.0, [0.0, 1.0 / 2000.0]), 2000.0);
        // 300 kg at 9000: the change is bound to 0.001 J = 9 m/s.
        near(collision_amounts(9000.0, [1.0 / 300.0, 0.0]), 1200.0);
        // 500 kg at 2000 N s: 1 m/s, nothing; nothing at 500 N s or below,
        // nor between two things that do not move.
        assert_eq!(collision_amounts(2000.0, [1.0 / 500.0, 0.0]), None);
        assert_eq!(collision_amounts(500.0, [1.0, 1.0]), None);
        assert_eq!(collision_amounts(1e9, [0.0, 0.0]), None);
        // Two of 1000 and 4000 kg: the change of the lighter, the lighter
        // mass.
        near(collision_amounts(10000.0, [1.0 / 1000.0, 1.0 / 4000.0]), 5000.0);
        assert_eq!(collision_amounts(f64::NAN, [1.0, 0.0]), None);
        // Above 0.1 m/s and not above 5 a pair is a touch; at 500 N s or
        // below, or at 0.1 m/s or less, nothing.
        assert_eq!(contact_met(2000.0, [1.0 / 500.0, 0.0]), Some(Met::Light));
        assert_eq!(contact_met(5000.0, [1.0 / 500.0, 0.0]), Some(Met::Light));
        assert_eq!(contact_met(500.0, [1.0, 1.0]), None);
        assert_eq!(contact_met(600.0, [1.0 / 10000.0, 0.0]), None);
        assert!(matches!(contact_met(20000.0, [1.0 / 2000.0, 0.0]), Some(Met::Hard(a)) if (a - 10000.0).abs() < 0.1));
    }

    /// `sub_1404F8940`: a touch is told only to the side whose other side
    /// burns, with amount 0 and the flag; a hard contact to every side,
    /// the flag the other's.
    #[test]
    fn a_touch_is_told_to_a_side_only_where_the_other_burns() {
        assert_eq!(pair_contacts(Met::Light, [Some(false), Some(false)]), []);
        assert_eq!(pair_contacts(Met::Light, [Some(true), Some(false)]), [(1, 0.0, true)]);
        assert_eq!(pair_contacts(Met::Light, [Some(false), Some(true)]), [(0, 0.0, true)]);
        assert_eq!(pair_contacts(Met::Light, [Some(true), Some(true)]), [(0, 0.0, true), (1, 0.0, true)]);
        // The ground burns nowhere.
        assert_eq!(pair_contacts(Met::Light, [Some(true), None]), []);
        assert_eq!(pair_contacts(Met::Hard(7.0), [Some(true), None]), [(0, 7.0, false)]);
        assert_eq!(pair_contacts(Met::Hard(7.0), [Some(false), Some(true)]), [(0, 7.0, true), (1, 7.0, false)]);
    }

    /// A tonne of one block let fall 50 m onto ground under Bullet: it
    /// lands at about 31 m/s, after some 190 ticks. In its first 300 ticks
    /// that does nothing; a vehicle older than that is damaged at the
    /// block, from below.
    #[test]
    fn a_heavy_block_that_falls_onto_the_ground_is_damaged_once_it_is_old_enough() {
        use sw_core::space::{with_backend, Backend};
        let mut catalog = Catalog::empty();
        let squares = sw_core::definition::Surface::squares([0; 3]);
        let cell = vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
        catalog.insert("01_block", ComponentDefinition { class: 0, mass: 1000.0, voxels: cell, buoyancy: squares, ..Default::default() });
        let text = r#"<vehicle><bodies><body><components><c d="01_block"><o/></c></components></body></bodies></vehicle>"#;
        for aged in [false, true] {
            with_backend(Backend::Bullet, || {
                let mut definition = Definition::parse(text, Some(&mut catalog)).unwrap();
                let logic = definition.logic.take();
                let transform = Transform { pos: [0.0, 150.0, 0.0], ..Transform::default() };
                let mut vehicles = vec![Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(1) }];
                let mut physics = Physics::new(None, Vec::new());
                let flat = |x: f64, z: f64| [x, 100.0, z];
                physics.space.add_ground(&[flat(-50.0, -50.0), flat(50.0, 50.0), flat(50.0, -50.0), flat(-50.0, -50.0), flat(-50.0, 50.0), flat(50.0, 50.0)]);
                assert!(physics.add(&mut vehicles[0]));
                if aged {
                    physics.ages.insert(1, 10 * QUIET_TICKS);
                }
                let mut met = Vec::new();
                for tick in 1..=280 {
                    physics.step(&mut vehicles, tick);
                    met.extend(physics.collisions(true).into_iter().map(|c| (tick, c)));
                }
                println!("physics: a tonne fallen 50 m, aged {aged}: {met:?}");
                if !aged {
                    assert!(met.is_empty(), "{met:?}");
                    return;
                }
                assert!(met.iter().any(|(_, c)| matches!(c.met, Met::Hard(a) if a > 0.0)), "{met:?}");
                for (_, c) in &met {
                    assert_eq!((c.at.vehicle_id, &c.at.bodies[..]), (1, &[0][..]));
                    // At the block's lower face, moved into it.
                    assert!(c.at.grid[1] < 0.0 && c.at.grid[1] > -0.125, "{:?}", c.at.grid);
                    assert_eq!(sw_core::damage::voxel(c.at.grid.map(|v| v as f32)), [0, 0, 0]);
                }
            });
        }
    }

    #[test]
    fn a_point_is_turned_back_into_the_body() {
        // A quarter turn about y takes +x to -z; turned back, -z is +x.
        let h = std::f32::consts::FRAC_1_SQRT_2;
        let back = unturn([0.0, h, 0.0, h], [0.0, 0.0, -1.0]);
        assert!((back[0] - 1.0).abs() < 1e-6 && back[1].abs() < 1e-6 && back[2].abs() < 1e-6, "{back:?}");
        assert_eq!(unturn([0.0, 0.0, 0.0, 1.0], [1.0, 2.0, 3.0]), [1.0, 2.0, 3.0]);
    }
}
