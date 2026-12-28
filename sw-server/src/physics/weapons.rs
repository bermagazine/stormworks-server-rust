//! What the weapons and their projectiles ask of the world
//! (`reference/notes/damage_weapons.md` 3, 4): the forces of the weapons'
//! ticks, the rays of the projectiles (`sub_1400F4BF0`), the voxels an
//! armour-piercing round passes (`sub_1403D14E0`) and what an explosion
//! overlaps (`sub_1400F5410`), over the Bullet world.
//!
//! The original's rigid bodies are the document's bodies; here a piece
//! may hold several. What is hit of a piece is the first of its document
//! bodies with a component at the voxel met (as `session::damage` finds
//! it), else its first; an explosion over a piece reaches each document
//! body of it [I].

use sw_core::drive::V3;
use sw_core::logic::weapon::Fired;
use sw_core::projectile::{BodyAt, Blast, CharacterAt, Flight, Overlapped, PassedVoxel, RayHit, Target, VehicleAt};
use sw_core::space::{BodyId, Wake};

use super::{Physics, Vehicle};

/// The ray of a projectile: group 127, mask 3215 (0x14049C1B6).
const RAY_GROUP: i32 = 127;
const RAY_MASK: i32 = 3215;
/// The blast's ghost: group 127, mask 255 (0x1404A1F0B).
const BLAST_GROUP: i32 = 127;
const BLAST_MASK: i32 = 255;

/// `v` turned back by the rotation `q` (x, y, z, w).
fn unturn(q: [f32; 4], v: [f64; 3]) -> [f64; 3] {
    turn([-q[0], -q[1], -q[2], q[3]], v)
}

/// `v` turned by the rotation `q` (x, y, z, w).
pub(super) fn turn(q: [f32; 4], v: [f64; 3]) -> [f64; 3] {
    let [x, y, z, w] = q.map(f64::from);
    let t = [2.0 * (y * v[2] - z * v[1]), 2.0 * (z * v[0] - x * v[2]), 2.0 * (x * v[1] - y * v[0])];
    [v[0] + w * t[0] + (y * t[2] - z * t[1]), v[1] + w * t[1] + (z * t[0] - x * t[2]), v[2] + w * t[2] + (x * t[1] - y * t[0])]
}

/// A body of the scene's objects an explosion's shell may push
/// (`sw_core::explosion`), by the object's id: a character's standing
/// capsule (entity `+1144`), a loose object's body (`+616`), a creature's
/// trunk (`+544`), or an animal's body, a kraken's trunk (`+560`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Shaken {
    Character(u32),
    Movable(u32),
    Creature(u32),
    Animal(u32),
}

impl Physics {
    /// The bodies of the scene's objects as the shell of an explosion meets
    /// them (0x1404F2320): their centres (`+120`) and masses (`+8`). Fish
    /// are not among them.
    pub(crate) fn shock_bodies(&self, out: &mut Vec<sw_core::explosion::Body<Shaken>>) {
        out.clear();
        for id in self.character_ids() {
            if let Some(c) = self.character_at(id, false) {
                out.push(sw_core::explosion::Body { key: Shaken::Character(id), centre: c.capsule, mass: c.mass });
            }
        }
        for id in self.movable_ids() {
            if let Some((centre, mass)) = self.movable_at(id) {
                out.push(sw_core::explosion::Body { key: Shaken::Movable(id), centre, mass });
            }
        }
        for c in self.creatures.iter() {
            if let Some(body) = self.space.npc_body(c.bodies.trunk) {
                out.push(sw_core::explosion::Body { key: Shaken::Creature(c.id), centre: body.position, mass: c.weighs() });
            }
        }
        for a in self.animals.iter() {
            if let Some(body) = self.space.npc_body(a.body) {
                out.push(sw_core::explosion::Body { key: Shaken::Animal(a.id), centre: body.position, mass: a.animal.weighs() });
            }
        }
    }

    /// The shell's push on one of them through its centre, for the next
    /// step (`event_set_impulse` with no offset, roused: `sub_14049E9D0`).
    pub(crate) fn shake(&mut self, key: Shaken, force: V3) {
        match key {
            Shaken::Character(id) => {
                if let Some(c) = self.character_at(id, false) {
                    self.push_character(id, force, c.capsule);
                }
            }
            Shaken::Movable(id) => {
                if let Some((centre, _)) = self.movable_at(id) {
                    self.push_movable(id, force, centre);
                }
            }
            Shaken::Creature(id) => {
                if let Some(body) = self.creatures.of(id).map(|c| c.bodies.trunk) {
                    self.space.npc_push(body, force);
                }
            }
            Shaken::Animal(id) => {
                if let Some(body) = self.animals.of(id).map(|a| a.body) {
                    self.space.npc_push(body, force);
                }
            }
        }
    }

    /// After a vehicle's logic tick: the forces its weapons made act in
    /// the step that follows (recoil rouses the body; the ammunition's
    /// weight does not), and what else they made is kept for the session
    /// ([`Physics::take_weapon_fire`]).
    pub(crate) fn weapon_fire(&mut self, at: Option<usize>, vehicle: &mut Vehicle) {
        let Some(logic) = vehicle.logic.as_mut() else { return };
        for fired in logic.take_fired() {
            match fired {
                Fired::Push { body, force, at: point, wake } => {
                    let Some(at) = at else { continue };
                    let b = &self.bodies[at];
                    // A body held at rest goes on being pushed as it last
                    // was, the rounds' weight with it: only a recoil is new.
                    if b.held && !wake {
                        continue;
                    }
                    let piece = b.piece_of.get(body as usize).copied().unwrap_or(0);
                    if let Some(p) = b.pieces.get(piece) {
                        self.space.push(p.id, force.map(f64::from), point, if wake { Wake::Always } else { Wake::Never });
                    }
                }
                other => self.fired.push((vehicle.id, other)),
            }
        }
    }

    /// The vehicle manager's receiver pass (`sub_14045A130`, after every
    /// vehicle's tick and before the connectors' scan): every receiver's
    /// `comp+984` is cleared, then each receiver, in the order of the
    /// world's vehicles and their weapons, joins every receiver of another
    /// body whose end meets its own (the last one met stays). Two of one
    /// vehicle hand rounds to each other; across vehicles only their
    /// `connected` outputs follow.
    pub(crate) fn pair_receivers(&mut self, vehicles: &mut [Vehicle]) {
        let mut ends = Vec::new();
        for (v, vehicle) in vehicles.iter_mut().enumerate() {
            let Some(logic) = vehicle.logic.as_mut() else { continue };
            if !logic.has_weapons() {
                continue;
            }
            logic.clear_weapon_peers();
            let Some(at) = self.bodies.iter().position(|b| b.vehicle == vehicle.id) else { continue };
            let frames = self.body_frames(at);
            ends.extend(logic.receiver_ends(&frames).into_iter().map(|e| (v, e)));
            self.frames = frames;
        }
        for (i, (va, a)) in ends.iter().enumerate() {
            for (j, (vb, b)) in ends.iter().enumerate() {
                if i == j || (va == vb && a.body == b.body) || !a.meets(b) {
                    continue;
                }
                if va == vb {
                    if let Some(logic) = vehicles[*va].logic.as_mut() {
                        logic.join_receivers(a.weapon, Some(b.weapon));
                    }
                } else {
                    for (v, w) in [(*va, a.weapon), (*vb, b.weapon)] {
                        if let Some(logic) = vehicles[v].logic.as_mut() {
                            logic.join_receivers(w, None);
                        }
                    }
                }
            }
        }
    }

    /// What the weapons made in the last tick of the vehicles' logic,
    /// besides forces: by vehicle.
    pub(crate) fn take_weapon_fire(&mut self) -> Vec<(u32, Fired)> {
        std::mem::take(&mut self.fired)
    }

    /// A force from a projectile or a blast on a body of a vehicle, for
    /// the next step (`event_set_impulse`, wake).
    pub(crate) fn push_vehicle(&mut self, vehicle: u32, body: u32, force: V3, at: [f64; 3]) {
        let Some(b) = self.bodies.iter().find(|b| b.vehicle == vehicle) else { return };
        let piece = b.piece_of.get(body as usize).copied().unwrap_or(0);
        if let Some(p) = b.pieces.get(piece) {
            let id = p.id;
            self.space.push(id, force.map(f64::from), at, Wake::Always);
        }
    }

    /// Not the original's (`SW_BLAST_WHOLE` not "0"): the pushes of one
    /// pass of impacts, each vehicle of several pieces taking the sum of
    /// its pieces' pushes shared out over all of them by mass, at their
    /// centres. The original pushes each piece the blast reaches with up to
    /// 30000 times its mass: a light turret on a pivot is thrown hundreds
    /// of metres a second off its hull, which no joint holds. The vehicle
    /// takes the same push in all, as one. A vehicle of one piece is pushed
    /// as the original pushes it.
    pub(crate) fn push_blast(&mut self, pushes: &[(u32, u32, V3, [f64; 3])]) {
        let mut done: Vec<u32> = Vec::new();
        for &(vehicle, ..) in pushes {
            if done.contains(&vehicle) {
                continue;
            }
            done.push(vehicle);
            let pieces = self.bodies.iter().find(|b| b.vehicle == vehicle).map_or(0, |b| b.pieces.len());
            if pieces <= 1 {
                for &(v, body, force, at) in pushes.iter().filter(|p| p.0 == vehicle) {
                    self.push_vehicle(v, body, force, at);
                }
                continue;
            }
            let mut sum = [0.0f64; 3];
            for p in pushes.iter().filter(|p| p.0 == vehicle) {
                for i in 0..3 {
                    sum[i] += f64::from(p.2[i]);
                }
            }
            let Some(b) = self.bodies.iter().find(|b| b.vehicle == vehicle) else { continue };
            let frames: Vec<_> = b.pieces.iter().filter_map(|p| self.space.frame(p.id).map(|f| (p.id, f.mass, f.centre))).collect();
            let total: f64 = frames.iter().map(|f| f.1).sum();
            if !(total > 0.0) || !sum.iter().all(|v| v.is_finite()) {
                continue;
            }
            for (id, mass, centre) in frames {
                let share = mass / total;
                self.space.push(id, sum.map(|v| v * share), centre, Wake::Always);
            }
        }
    }

    /// The velocity of the piece that holds a document body (m/s, world).
    pub(crate) fn piece_velocity(&self, vehicle: u32, body: u32) -> Option<[f64; 3]> {
        let b = self.bodies.iter().find(|b| b.vehicle == vehicle)?;
        let p = b.pieces.get(*b.piece_of.get(body as usize)?)?;
        Some(self.space.frame(p.id)?.velocity)
    }

    /// A world point in the space of a document body: from its centre of
    /// mass, `centre` that centre in the grid.
    pub(crate) fn body_local(&self, vehicle: u32, body: u32, centre: [f32; 3], point: [f64; 3]) -> Option<V3> {
        let b = self.bodies.iter().find(|b| b.vehicle == vehicle)?;
        let p = b.pieces.get(*b.piece_of.get(body as usize)?)?;
        let f = self.space.frame(p.id)?;
        let local = unturn(f.rotation, [0, 1, 2].map(|i| point[i] - f.centre[i]));
        Some([0, 1, 2].map(|i| (local[i] + p.centre[i] - f64::from(centre[i])) as f32))
    }

    /// The world point of a point of a document body, from its centre of
    /// mass (`rigid * local`); `centre` that centre in the grid.
    pub(crate) fn body_world(&self, vehicle: u32, body: u32, centre: [f32; 3], local: V3) -> Option<[f64; 3]> {
        let b = self.bodies.iter().find(|b| b.vehicle == vehicle)?;
        let p = b.pieces.get(*b.piece_of.get(body as usize)?)?;
        let f = self.space.frame(p.id)?;
        let grid = [0, 1, 2].map(|i| f64::from(local[i]) + f64::from(centre[i]) - p.centre[i]);
        let w = turn(f.rotation, grid);
        Some([0, 1, 2].map(|i| f.centre[i] + w[i]))
    }

    /// The piece of a body id and the vehicle's place in `bodies`.
    pub(super) fn piece_of_id(&self, id: BodyId) -> Option<(usize, usize)> {
        self.rigid.iter().copied().find(|&(at, piece)| self.bodies[at].pieces[piece].id == id)
    }

    /// A part's object that carries its body's owner record (a class-41
    /// wheel's ball, a door's leaf): the vehicle's place in `bodies` and the
    /// document body (`parts::Placed::owned`).
    pub(super) fn owner_of_part(&self, id: BodyId) -> Option<(usize, u32)> {
        self.bodies.iter().enumerate().find_map(|(at, b)| b.parts.owner_of(id).map(|body| (at, body)))
    }

    /// A world point in a piece's grid (metres).
    pub(super) fn grid_of(&self, at: usize, piece: usize, point: [f64; 3]) -> Option<[f64; 3]> {
        let p = &self.bodies[at].pieces[piece];
        let f = self.space.frame(p.id)?;
        let local = unturn(f.rotation, [0, 1, 2].map(|i| point[i] - f.centre[i]));
        Some([0, 1, 2].map(|i| local[i] + p.centre[i]))
    }

    /// The document bodies a piece holds, in their order.
    pub(super) fn bodies_of(&self, at: usize, piece: usize) -> impl Iterator<Item = u32> + '_ {
        self.bodies[at].piece_of.iter().enumerate().filter(move |&(_, &k)| k == piece).map(|(b, _)| b as u32)
    }
}

/// The world a projectile flies through.
pub(crate) struct Range<'a> {
    pub physics: &'a Physics,
    pub vehicles: &'a [Vehicle],
    pub weather: Option<&'a sw_core::weather::Weather>,
}

impl Range<'_> {
    fn vehicle(&self, id: u32) -> Option<&Vehicle> {
        self.vehicles.iter().find(|v| v.id == id)
    }

    /// What a body id met at a point is: a document body of a vehicle.
    fn target(&self, id: Option<BodyId>, point: [f64; 3]) -> Target {
        // A bone's hit box: type 2, the character's; the head's is a head
        // shot (`entity[149 + head bone]`).
        if let Some((id, head)) = id.and_then(|id| self.physics.hitbox_of(id)) {
            return Target::Character { id, head };
        }
        if let Some((id, object_type)) = id.and_then(|id| self.physics.movable_of_body(id)) {
            return Target::Object { id, object_type };
        }
        // A wheel's ball or a door's leaf is its body's (case 1).
        if let Some((at, body)) = id.and_then(|id| self.physics.owner_of_part(id)) {
            return Target::Body { vehicle: self.physics.bodies[at].vehicle, body };
        }
        let Some((at, piece)) = id.and_then(|id| self.physics.piece_of_id(id)) else {
            // A rotor's or propeller's blades (type 5).
            if let Some((vehicle, body)) = id.and_then(|id| self.physics.owner_of_blades(self.vehicles, id)) {
                return Target::Part { vehicle, body };
            }
            return Target::Other;
        };
        let vehicle_id = self.physics.bodies[at].vehicle;
        let grid = self.physics.grid_of(at, piece, point);
        let voxel = grid.map(|g| sw_core::damage::voxel(g.map(|v| v as f32)));
        let logic = self.vehicle(vehicle_id).and_then(|v| v.logic.as_ref());
        let found = match (voxel, logic) {
            (Some(voxel), Some(logic)) => self.physics.bodies_of(at, piece).find(|&b| logic.damage().component_at(b, voxel).is_some()),
            _ => None,
        };
        match found.or_else(|| self.physics.bodies_of(at, piece).next()) {
            Some(body) => Target::Body { vehicle: vehicle_id, body },
            None => Target::Other,
        }
    }
}

impl Flight for Range<'_> {
    fn ray_all(&self, from: [f64; 3], to: [f64; 3], hits: &mut Vec<RayHit>) {
        for h in self.physics.space.ray_all(from, to, RAY_GROUP, RAY_MASK) {
            let target = if h.ground { Target::Other } else { self.target(h.body, h.point) };
            hits.push(RayHit { target, point: h.point, normal: h.normal.map(|v| v as f32), object: h.body.map_or(0, |b| b.key()) });
        }
    }

    fn water(&self, x: f64, z: f64) -> f64 {
        self.physics.space.water_height(x, z)
    }

    fn wind(&self, at: [f64; 3]) -> V3 {
        self.weather.map_or([0.0; 3], |w| w.wind_at(at))
    }

    /// The voxels of the vehicle's pieces the segment crosses, by a walk
    /// through the grid of each piece (a voxel's cell is its centre
    /// +-0.125 m), ordered along the segment; only voxels with a
    /// component, as the body's voxel map has them. The original walks
    /// the body's octree (`sub_1403D14E0` -> `sub_140702110`), which was
    /// not read: the order of voxels the segment enters at the same
    /// distance is not the original's [I].
    fn passed_voxels(&self, vehicle: u32, from: [f64; 3], to: [f64; 3], out: &mut Vec<PassedVoxel>) -> bool {
        let Some(v) = self.vehicle(vehicle) else { return false };
        // `sub_1404F01C0`, line 544: none of an invulnerable vehicle.
        if v.record.invulnerable {
            return false;
        }
        let Some(logic) = v.logic.as_ref() else { return false };
        let Some(at) = self.physics.bodies.iter().position(|b| b.vehicle == vehicle) else { return false };
        let mut found: Vec<(f64, PassedVoxel)> = Vec::new();
        for piece in 0..self.physics.bodies[at].pieces.len() {
            let (Some(a), Some(b)) = (self.physics.grid_of(at, piece, from), self.physics.grid_of(at, piece, to)) else { continue };
            let Some(f) = self.physics.space.frame(self.physics.bodies[at].pieces[piece].id) else { continue };
            let p_centre = self.physics.bodies[at].pieces[piece].centre;
            for (t, cell) in cells(a, b) {
                let hit = self.physics.bodies_of(at, piece).find_map(|body| {
                    let c = logic.damage().component_at(body, cell)?;
                    Some(logic.damage().mass(body, c).unwrap_or((0.0, 0)))
                });
                let Some(component) = hit else { continue };
                let local = [0, 1, 2].map(|i| f64::from(cell[i]) * 0.25 - p_centre[i]);
                let w = turn(f.rotation, local);
                let point = [0, 1, 2].map(|i| f.centre[i] + w[i]);
                found.push((t, PassedVoxel { point, component: Some(component) }));
            }
        }
        found.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap_or(std::cmp::Ordering::Equal));
        out.extend(found.into_iter().map(|(_, v)| v));
        true
    }
}

/// The voxels a segment of a grid (metres) passes, with where along it
/// (0..1) it enters each.
pub(super) fn cells(a: [f64; 3], b: [f64; 3]) -> Vec<(f64, [i32; 3])> {
    let s = a.map(|v| v / 0.25);
    let e = b.map(|v| v / 0.25);
    let d = [e[0] - s[0], e[1] - s[1], e[2] - s[2]];
    let mut cell = s.map(|v| (v + 0.5).floor() as i32);
    let last = e.map(|v| (v + 0.5).floor() as i32);
    let step = d.map(|v| if v > 0.0 { 1 } else if v < 0.0 { -1 } else { 0 });
    let mut next = [0.0f64; 3];
    let mut delta = [f64::INFINITY; 3];
    for i in 0..3 {
        if step[i] != 0 {
            let boundary = f64::from(cell[i]) + 0.5 * f64::from(step[i]);
            next[i] = (boundary - s[i]) / d[i];
            delta[i] = 1.0 / d[i].abs();
        } else {
            next[i] = f64::INFINITY;
        }
    }
    let mut out = vec![(0.0, cell)];
    let mut guard = 0;
    while cell != last && guard < 4096 {
        guard += 1;
        let i = if next[0] <= next[1] && next[0] <= next[2] { 0 } else if next[1] <= next[2] { 1 } else { 2 };
        if next[i] > 1.0 {
            break;
        }
        cell[i] += step[i];
        out.push((next[i], cell));
        next[i] += delta[i];
    }
    out
}

/// The world an explosion is in (host).
pub(crate) struct Field<'a> {
    pub physics: &'a mut Physics,
    pub vehicles: &'a [Vehicle],
    pub vehicle_damage: bool,
    /// `player_damage` (settings+75): what the characters with bodies,
    /// all players' (`char_type` 0), may be hurt by.
    pub player_damage: bool,
    /// `npc_damage` (settings+76): the same for those that are no player's.
    pub npc_damage: bool,
    pub seed: &'a mut u32,
    /// What [`Blast::vehicle`] found of each vehicle: nothing moves while
    /// a field lives (the effects are applied after), and a vehicle's box
    /// is a walk over all of its parts (a vehicle of 11 610 took a tenth
    /// of a millisecond, for each of a quarter of a million fragments).
    pub boxes: std::cell::RefCell<sw_core::hash::HashMap<u32, Option<VehicleAt>>>,
}

impl Field<'_> {
    /// [`Blast::vehicle`] as the world is now.
    fn vehicle_now(&self, vehicle: u32) -> Option<VehicleAt> {
        let v = self.vehicles.iter().find(|v| v.id == vehicle)?;
        let at = self.at_of(vehicle)?;
        let b = &self.physics.bodies[at];
        let damage = v.logic.as_ref().map(|logic| logic.damage());
        let mut bodies: Vec<([f64; 3], f32)> = b
            .piece_of
            .iter()
            .enumerate()
            .filter_map(|(body, piece)| {
                let p = b.pieces.get(*piece)?;
                let f = self.physics.space.frame(p.id)?;
                let [low, high] = damage?.extent(body as u32)?;
                let w = turn(f.rotation, [0, 1, 2].map(|i| (low[i] + high[i]) * 0.5 - p.centre[i]));
                let half = (0..3).map(|i| high[i] - low[i]).fold(0.0f64, f64::max) as f32 * 0.5;
                Some(([0, 1, 2].map(|i| f.centre[i] + w[i]), half))
            })
            .collect();
        if bodies.is_empty() {
            // Nothing known of its shape: it fits in no blast.
            bodies.push(([f64::INFINITY; 3], 0.0));
        }
        Some(VehicleAt { invulnerable: v.record.invulnerable, bodies })
    }

    fn at_of(&self, vehicle: u32) -> Option<usize> {
        self.physics.bodies.iter().position(|b| b.vehicle == vehicle)
    }
}

impl Blast for Field<'_> {
    fn vehicle_damage(&self) -> bool {
        self.vehicle_damage
    }

    /// A vehicle in the world with logic; for the whole-vehicle test the
    /// box of each document body as it is in the body, whichever way that
    /// is turned: its centre in the world and half its longest side
    /// (`sub_1404F6220` of v1.15.33, lines 330..362, `body+800..+840`).
    fn vehicle(&self, vehicle: u32) -> Option<VehicleAt> {
        if let Some(found) = self.boxes.borrow().get(&vehicle) {
            return found.clone();
        }
        let found = self.vehicle_now(vehicle);
        self.boxes.borrow_mut().insert(vehicle, found.clone());
        found
    }

    fn body(&self, vehicle: u32, body: u32) -> Option<BodyAt> {
        let at = self.at_of(vehicle)?;
        let b = &self.physics.bodies[at];
        let p = b.pieces.get(*b.piece_of.get(body as usize)?)?;
        let f = self.physics.space.frame(p.id)?;
        Some(BodyAt { vehicle, body, centre: f.centre, mass: p.mass as f32 })
    }

    fn body_point(&self, vehicle: u32, body: u32, local: V3) -> Option<[f64; 3]> {
        let v = self.vehicles.iter().find(|v| v.id == vehicle)?;
        let centre = *v.definition.centres.get(body as usize)?;
        self.physics.body_world(vehicle, body, centre, local)
    }

    fn overlap(&mut self, centre: [f64; 3], radius: f32, out: &mut Vec<Overlapped>) {
        for id in self.physics.space.sphere_overlaps(centre, f64::from(radius), BLAST_GROUP, BLAST_MASK) {
            // A character's bodies and ghosts carry its entity's user data.
            if let Some(character) = id.and_then(|id| self.physics.character_of_body(id)) {
                out.push(Overlapped::Character { id: character });
                continue;
            }
            if let Some((id, object_type)) = id.and_then(|id| self.physics.movable_of_body(id)) {
                out.push(Overlapped::Object { id, object_type });
                continue;
            }
            // Each object with its body's owner record is one more hit of
            // that body (no object is passed over twice, but nothing joins
            // the objects of one body: the preset tractor's hull, its four
            // wheels' balls and its sliding door's leaf make six events 53
            // from one grenade, here as in the original's recording).
            if let Some((at, body)) = id.and_then(|id| self.physics.owner_of_part(id)) {
                out.push(Overlapped::Body { vehicle: self.physics.bodies[at].vehicle, body, object: id.map_or(0, |b| b.key()) });
                continue;
            }
            let Some((at, piece)) = id.and_then(|id| self.physics.piece_of_id(id)) else {
                out.push(Overlapped::Other);
                continue;
            };
            let vehicle = self.physics.bodies[at].vehicle;
            let bodies: Vec<u32> = self.physics.bodies_of(at, piece).collect();
            let object = id.map_or(0, |b| b.key());
            out.extend(bodies.into_iter().map(|body| Overlapped::Body { vehicle, body, object }));
        }
    }

    /// The host's loose objects with bodies (`movables`).
    fn object(&self, id: u32) -> Option<([f64; 3], f32)> {
        self.physics.movable_at(id)
    }

    fn character(&self, id: u32) -> Option<CharacterAt> {
        let hurts = if self.physics.is_npc(id) { self.npc_damage } else { self.player_damage };
        self.physics.character_at(id, hurts)
    }

    /// The host's `rand()` (MSVC: `214013 s + 2531011`, bits 16..30).
    fn rand01(&mut self) -> f32 {
        *self.seed = self.seed.wrapping_mul(214_013).wrapping_add(2_531_011);
        ((*self.seed >> 16) & 0x7FFF) as f32 / 32767.0
    }
}

#[cfg(test)]
mod tests {
    use super::cells;
    use super::super::Physics;
    use super::{Field, Range};
    use crate::vehicle::{Definition, Vehicle};
    use sw_core::definition::{Catalog, ComponentDefinition, Voxel};
    use sw_core::projectile::{Effect, Projectile, Projectiles, Target, NO_OWNER};
    use sw_proto::Transform;

    /// A round fired at a block under Bullet meets it (the all-hits ray of
    /// `sw-bullet`), damages it and pushes it; a shell of high explosive
    /// beside it reaches it through the blast's overlap.
    #[test]
    fn a_round_hits_a_vehicle_and_a_blast_reaches_it() {
        use sw_core::space::{with_backend, Backend};
        let mut catalog = Catalog::empty();
        let squares = sw_core::definition::Surface::squares([0; 3]);
        let cell = vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
        catalog.insert("01_block", ComponentDefinition { class: 0, mass: 1000.0, voxels: cell, buoyancy: squares, ..Default::default() });
        let text = r#"<vehicle><bodies><body><components><c d="01_block"><o/></c></components></body></bodies></vehicle>"#;
        with_backend(Backend::Bullet, || {
            let mut definition = Definition::parse(text, Some(&mut catalog)).unwrap();
            let logic = definition.logic.take();
            let transform = Transform { pos: [0.0, 150.0, 0.0], ..Transform::default() };
            let mut vehicles = vec![Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(1) }];
            let mut physics = Physics::new(None, Vec::new());
            assert!(physics.add(&mut vehicles[0]));
            physics.step(&mut vehicles, 1);
            let at = physics.space.frame(physics.bodies[0].pieces[0].id).unwrap().centre;
            let mut shots = Projectiles::default();
            shots.spawn(Projectile::new(7, 0, [at[0] - 20.0, at[1], at[2]], [1000.0, 0.0, 0.0], [1.0, 0.0, 0.0], 0.0, NO_OWNER));
            for _ in 0..3 {
                let range = Range { physics: &physics, vehicles: &vehicles, weather: None };
                shots.fly(&range);
            }
            assert!(shots.list.is_empty());
            let impact = shots.impacts[0];
            assert_eq!(impact.hit, Some(Target::Body { vehicle: 1, body: 0 }));
            assert!((impact.position[0] - (at[0] - 0.125)).abs() < 0.01, "{:?} {at:?}", impact.position);
            // A shell of high explosive 2 m beside it, in the air.
            shots.push_impact(12, 1, [at[0], at[1] + 2.0, at[2]], [0.0; 3], [0.0; 3], 1.0, true, None);
            let mut seed = 1;
            let mut out = Vec::new();
            let mut field = Field { physics: &mut physics, vehicles: &vehicles, vehicle_damage: true, player_damage: true, npc_damage: true, seed: &mut seed, boxes: Default::default() };
            shots.process(&mut field, true, |_| false, &mut out);
            println!("physics: effects of a round and a blast at a block: {out:?}");
            assert!(matches!(out[0], Effect::Push { vehicle: 1, body: 0, .. }));
            assert!(matches!(out[1], Effect::Damage { vehicle: 1, body: 0, amount, effects: false, .. } if (amount - 980.0).abs() < 5.0));
            assert!(out.iter().any(|e| matches!(e, Effect::Damage { vehicle: 1, effects: true, amount, .. } if *amount == 5000.0)));
        });
    }

    /// An explosion of event 117 of magnitude 1, 4 m above a 1 t block
    /// and 10 m from a grenade, under Bullet (`sub_14049E060`): its first
    /// tick's impact (ammunition 14, energy 3) reaches the block through
    /// the blast's overlap (22.5 m) with 15 000 and the block fits within
    /// 15 m, so the whole vehicle goes; the shell passes the grenade in
    /// its second tick (5.7 to 11.4 m) and pushes it away by `min(1 /
    /// 11.43 * 500000, 25 * 30000)` for a step: about 29 m/s.
    #[test]
    fn an_explosion_of_event_117_destroys_a_small_vehicle_and_throws_a_grenade() {
        use sw_core::explosion::Blasts;
        use sw_core::space::{with_backend, Backend};
        use sw_proto::object::{Body as ObjectBody, Object};
        let mut catalog = Catalog::empty();
        let squares = sw_core::definition::Surface::squares([0; 3]);
        let cell = vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
        catalog.insert("01_block", ComponentDefinition { class: 0, mass: 1000.0, voxels: cell, buoyancy: squares, ..Default::default() });
        let text = r#"<vehicle><bodies><body><components><c d="01_block"><o/></c></components></body></bodies></vehicle>"#;
        with_backend(Backend::Bullet, || {
            let mut definition = Definition::parse(text, Some(&mut catalog)).unwrap();
            let logic = definition.logic.take();
            let transform = Transform { pos: [0.0, 150.0, 0.0], ..Transform::default() };
            let mut vehicles = vec![Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(1) }];
            let mut physics = Physics::new(None, Vec::new());
            assert!(physics.add(&mut vehicles[0]));
            physics.step(&mut vehicles, 1);
            let at = physics.space.frame(physics.bodies[0].pieces[0].id).unwrap().centre;
            let place = [at[0], at[1] + 4.0, at[2]];
            let mut m = [0.0f64; 16];
            m[0] = 1.0;
            m[5] = 1.0;
            m[10] = 1.0;
            m[15] = 1.0;
            m[12] = place[0] + 10.0;
            m[13] = place[1];
            m[14] = place[2];
            let loose = vec![Object::new(9, ObjectBody::Other(67), m)];
            physics.keep_movables(&loose);
            let mut blasts = Blasts::default();
            blasts.spawn(place, 1.0, 1.0, || 0);
            let mut shots = Projectiles::default();
            let mut pushed = Vec::new();
            for tick in 1..=3 {
                let mut bodies = Vec::new();
                physics.shock_bodies(&mut bodies);
                let mut pushes = Vec::new();
                blasts.step(&bodies, &mut shots, &mut pushes);
                if tick == 1 {
                    assert_eq!(shots.impacts.len(), 1);
                    let mut seed = 1;
                    let mut out = Vec::new();
                    let mut field = Field { physics: &mut physics, vehicles: &vehicles, vehicle_damage: true, player_damage: true, npc_damage: true, seed: &mut seed, boxes: Default::default() };
                    shots.process(&mut field, true, |_| false, &mut out);
                    println!("physics: effects of an explosion of event 117 above a block: {out:?}");
                    assert!(out.iter().any(|e| matches!(e, Effect::Damage { vehicle: 1, body: 0, amount, effects: true, .. } if *amount == 15_000.0)));
                    assert!(out.iter().any(|e| matches!(e, Effect::Destroy { vehicle: 1 })));
                    // The fragments of ammunition 14: clamp(5 E, 5, 20).
                    assert_eq!(shots.list.len(), 15);
                }
                for p in &pushes {
                    physics.shake(p.key, p.force);
                }
                pushed.extend(pushes.into_iter().map(|p| (tick, p)));
                physics.keep_movables(&loose);
                physics.step(&mut vehicles, 1);
            }
            assert_eq!(pushed.len(), 1, "{pushed:?}");
            let (tick, p) = pushed[0];
            assert_eq!((tick, p.key), (2, super::Shaken::Movable(9)));
            // The grenade has fallen a little (and been thrown by the
            // impact's own blast): nearly all along x.
            assert!((p.force[0] - 43_750.0).abs() < 20.0 && p.force[1].abs() < 50.0, "{:?}", p.force);
            let (_, v, _) = physics.movable_state(9).unwrap();
            println!("physics: the grenade after the shell: {v:?}");
            assert!(v[0] > 20.0, "{v:?}");
        });
    }

    #[test]
    fn a_segment_walks_the_voxels_it_crosses_in_order() {
        // From the centre of voxel 0 along x to the centre of voxel 3.
        let walk = cells([0.0, 0.0, 0.0], [0.75, 0.0, 0.0]);
        let order: Vec<[i32; 3]> = walk.iter().map(|(_, c)| *c).collect();
        assert_eq!(order, [[0, 0, 0], [1, 0, 0], [2, 0, 0], [3, 0, 0]]);
        assert!((walk[1].0 - 1.0 / 6.0).abs() < 1e-9);
        // A diagonal steps one axis at a time.
        let walk = cells([0.0, 0.0, 0.0], [0.25, 0.25, 0.0]);
        assert_eq!(walk.len(), 3);
        assert_eq!(walk.last().unwrap().1, [1, 1, 0]);
    }
}
