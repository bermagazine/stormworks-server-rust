//! The animals of the sea the host swims (`sw_core::animal`): a body for
//! each animal among the objects near a player, the water and its own
//! strokes on it before the step, and where it is after it. Addresses are
//! those of v1.15.33.
//!
//! Not here: the wake it leaves.

use sw_core::animal::{kraken, Animal, Frame, Kind};
use sw_core::hash::IdMap;
use sw_core::space::BodyId;
use sw_proto::object::{Body as ObjectBody, Object};

use super::by_id::Numbered;
use super::Physics;
use crate::sensing::{SonarBody, CAPSULES};
use crate::vehicle::Vehicle;

/// The filter group and mask of an animal's feelers and jaws.
pub(crate) const FEELS: (i32, i32) = (127, 255);

#[derive(Debug, Clone)]
pub(crate) struct Beast {
    /// The object's id.
    pub id: u32,
    pub body: BodyId,
    /// A kraken's bodies: `body` is the first of them. None for others.
    pub limbs: Vec<BodyId>,
    pub animal: Animal,
}

impl Beast {
    pub fn is(&self, body: BodyId) -> bool {
        self.body == body || self.limbs.contains(&body)
    }

    /// Its bodies as a sonar's ping meets them.
    pub(super) fn sonar_bodies(&self, lists: &mut [Vec<SonarBody>; 6]) {
        if self.limbs.is_empty() {
            lists[CAPSULES].push(SonarBody::Living(self.body, self.animal.weighs()));
        }
        lists[CAPSULES].extend(self.limbs.iter().enumerate().map(|(i, id)| SonarBody::Living(*id, kraken::mass(i))));
    }
}

impl Numbered for Beast {
    fn number(&self) -> u32 {
        self.id
    }
}

/// The nearest thing a ray met.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Struck {
    /// A body of a vehicle: its place among them, and the body.
    Vehicle(u32, u32),
    /// A character or an animal, by its object's id.
    Living(u32),
    Else,
}

const IDENTITY: [f64; 16] = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

/// The jaws' frame on an animal's body: turned a quarter about its X.
fn jaws(at: [f64; 3]) -> [f64; 16] {
    let (s, c) = 1.570_796_370_506_287f64.sin_cos();
    [1.0, 0.0, 0.0, 0.0, 0.0, c, s, 0.0, 0.0, -s, c, 0.0, at[0], at[1], at[2], 1.0]
}

/// The matrix of `b` on `a` (`sub_1400DD9F0`), by the axes.
fn product(a: &[f64; 16], b: &[f64; 16]) -> [f64; 16] {
    std::array::from_fn(|i| {
        let (col, row) = (i / 4, i % 4);
        (0..4).map(|k| a[k * 4 + row] * b[col * 4 + k]).sum()
    })
}

/// `m` as seen from the rigid `frame`.
fn within(frame: &[f64; 16], m: &[f64; 16]) -> [f64; 16] {
    let mut out = [0.0; 16];
    for col in 0..4 {
        let v: [f64; 3] = std::array::from_fn(|k| m[col * 4 + k] - if col == 3 { frame[12 + k] } else { 0.0 });
        for row in 0..3 {
            out[col * 4 + row] = (0..3).map(|k| frame[row * 4 + k] * v[k]).sum();
        }
    }
    out[15] = 1.0;
    out
}

impl Physics {
    /// The animals now near a player, each with a body: a new one gets it
    /// where it is, one no longer there loses it.
    pub(crate) fn keep_animals(&mut self, objects: &[Object]) {
        self.animals_gone(objects);
        for object in objects {
            let ObjectBody::Animal { vitals, animal_type, scale, .. } = &object.body else { continue };
            let id = object.id as u32;
            let alive = vitals.health > 0.0;
            if let Some(known) = self.animals.of_mut(id) {
                known.animal.alive = alive;
                continue;
            }
            let Some(kind) = Kind::of(*animal_type) else { continue };
            self.want_ground(object.position());
            let mut animal = Animal::new(kind, *scale, object.position());
            animal.alive = alive;
            let limbs = if kind == Kind::Kraken { self.kraken_limbs(object) } else { Vec::new() };
            let body = limbs.first().copied().unwrap_or_else(|| {
                let (radius, length, mass) = animal.body();
                self.space.add_animal(radius, length, mass, &object.transform)
            });
            self.animals.push(Beast { id, body, limbs, animal });
        }
    }

    /// The bodies of a kraken where its object is (`sub_140449520`).
    fn kraken_limbs(&mut self, object: &Object) -> Vec<BodyId> {
        let mut limbs: Vec<BodyId> = Vec::with_capacity(kraken::PARTS);
        for limb in kraken::limbs(&object.transform) {
            let body = self.space.add_kraken_limb(&limb, object.position());
            if let Some((from, frames, [swing, twist])) = limb.hangs {
                self.space.keep_apart(limbs[from], body);
                self.space.add_ragdoll_joint(limbs[from], body, frames, swing, twist);
            }
            limbs.push(body);
        }
        limbs
    }

    fn animals_gone(&mut self, objects: &[Object]) {
        if self.animals.is_empty() {
            return;
        }
        let here: IdMap<()> = objects.iter().map(|o| (o.id as u32, ())).collect();
        let space = &mut self.space;
        self.animals.retain(|a| {
            let keep = here.contains_key(&a.id);
            if !keep {
                for body in a.limbs.iter().rev() {
                    space.remove(*body);
                }
                if a.limbs.is_empty() {
                    space.remove(a.body);
                }
            }
            keep
        });
    }

    /// Where the animals are, for the ground under them.
    pub(super) fn animal_places(&self) -> impl Iterator<Item = [f64; 3]> + '_ {
        self.animals.iter().filter_map(|a| Some(self.space.npc_body(a.body)?.position))
    }

    /// The animals' ticks before the step (`sub_14044CC30`).
    pub(crate) fn animals_tick(&mut self, vehicles: &[Vehicle], tick: u32) {
        if self.animals.is_empty() {
            return;
        }
        let rooms = self.rooms(vehicles);
        // A copy, so that the feelers still know whose body is whose.
        let mut animals = self.animals.clone();
        for a in animals.iter_mut() {
            let Some(frame) = self.animal_frame(a.body) else { continue };
            // A whale turns from a vehicle, the others do not.
            let shy = a.animal.kind == Kind::Whale;
            let mut feel = |from, to| match self.first_struck(from, to) {
                Some(Struck::Vehicle(..)) => shy,
                Some(Struck::Living(_)) | None => false,
                Some(Struck::Else) => true,
            };
            if a.animal.kind == Kind::Kraken {
                let parts: Vec<Frame> = a.limbs.iter().filter_map(|b| self.animal_frame(*b)).collect();
                // The sea's water, whatever hull is about it.
                let stir = a.animal.tick_arms(&parts, tick, &mut |at| self.sea_at(at), &mut feel);
                for (limb, p) in stir.pushes {
                    self.space.npc_push_at(a.limbs[limb], p.force, p.at);
                }
                for (body, [linear, angular]) in a.limbs.iter().zip(stir.damping) {
                    self.space.npc_damping(*body, linear, angular);
                }
                continue;
            }
            let (water, _) = self.water_in(vehicles, &rooms, frame.at);
            let (pushes, [linear, angular]) = a.animal.tick(&frame, water, tick, &mut feel);
            for p in pushes {
                self.space.npc_push_at(a.body, p.force, p.at);
            }
            self.space.npc_damping(a.body, linear, angular);
            self.space.npc_rouse(a.body);
        }
        self.animals = animals;
    }

    pub(crate) fn animal_frame(&self, body: BodyId) -> Option<Frame> {
        let b = self.space.npc_body(body)?;
        let m = b.matrix();
        Some(Frame { at: b.position, axes: [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]], velocity: b.velocity.map(|v| v as f32) })
    }

    /// What a body belongs to.
    fn whose(&self, body: Option<BodyId>) -> Struck {
        let Some(body) = body else { return Struck::Else };
        if let Some(a) = self.animals.iter().find(|a| a.is(body)) {
            return Struck::Living(a.id);
        }
        if let Some(id) = self.character_of(body) {
            return Struck::Living(id);
        }
        if let Some(c) = self.creatures.iter().find(|c| c.is(body)) {
            return Struck::Living(c.id);
        }
        if let Some((at, piece)) = self.piece_of_id(body) {
            let b = &self.bodies[at];
            let part = b.piece_of.iter().position(|p| *p == piece).unwrap_or(0);
            return Struck::Vehicle(b.vehicle, part as u32);
        }
        match self.owner_of_part(body) {
            Some((at, part)) => Struck::Vehicle(self.bodies[at].vehicle, part),
            None => Struck::Else,
        }
    }

    /// The first thing on the way from one point to another
    /// (`sub_1401053D0`).
    pub(crate) fn first_struck(&self, from: [f64; 3], to: [f64; 3]) -> Option<Struck> {
        let hits = self.space.ray_all(from, to, FEELS.0, FEELS.1);
        let first = hits.into_iter().min_by(|a, b| a.fraction.total_cmp(&b.fraction))?;
        Some(self.whose(first.body))
    }

    /// Everything on the way, in the order Bullet gives it
    /// (`sub_140105980`).
    pub(crate) fn all_struck(&self, from: [f64; 3], to: [f64; 3]) -> Vec<Struck> {
        self.space.ray_all(from, to, FEELS.0, FEELS.1).into_iter().map(|h| self.whose(h.body)).collect()
    }

    /// A vehicle caught by an animal hangs on it by its heaviest body as
    /// it is then (`sub_1404A4910`).
    pub(crate) fn tie_animal_to_vehicle(&mut self, id: u32, vehicle: &crate::vehicle::Vehicle) {
        let Some(at) = self.animals.place(id) else { return };
        let (body, scale) = (self.animals[at].body, f64::from(self.animals[at].animal.scale));
        let Some(b) = self.bodies.iter().find(|b| b.vehicle == vehicle.id) else { return };
        let masses = &vehicle.definition.body_masses;
        let Some(heaviest) = (0..masses.len()).reduce(|best, k| if masses[k] > masses[best] { k } else { best }) else { return };
        let Some(piece) = b.piece_of.get(heaviest).and_then(|p| b.pieces.get(*p)).map(|p| p.id) else { return };
        let (Some(animal), Some((place, turn))) = (self.space.npc_body(body), self.space.pose64(piece)) else { return };
        let jaws = jaws([0.0, 1.75 * scale, 0.25 * scale]);
        let hull = super::movables::matrix_of(place, turn);
        let on_hull = within(&hull, &product(&animal.matrix(), &jaws));
        self.space.tie_animal(body, piece, [jaws, on_hull]);
        self.animals[at].animal.tied = true;
    }

    /// A character caught by it: an NPC's ragdoll hangs at its jaws by the
    /// ninth of its bones (`sub_1404A4650`). A player's body is his own
    /// client's to hang there.
    pub(crate) fn tie_animal_to_character(&mut self, id: u32, character: u32) {
        let bone = self.ragdoll_of(character).get(8).copied();
        let Some(a) = self.animals.of_mut(id) else { return };
        (a.animal.holds, a.animal.tied) = (Some(character), true);
        let scale = f64::from(a.animal.scale);
        let body = a.body;
        self.npc_dragged(character, true);
        if let Some(bone) = bone {
            self.space.tie_animal(body, bone, [jaws([-0.140_000_000_596_046_45 * scale, 1.75 * scale, 0.25 * scale]), IDENTITY]);
        }
    }

    /// It lets go; the character it had.
    pub(crate) fn untie_animal(&mut self, id: u32) -> Option<u32> {
        let a = self.animals.of_mut(id)?;
        a.animal.tied = false;
        let (body, held) = (a.body, a.animal.holds.take());
        self.space.untie_animal(body);
        if let Some(held) = held {
            self.npc_dragged(held, false);
        }
        held
    }

    /// Where an animal is, as its object's matrix.
    pub(crate) fn animal_transform(&self, id: u32) -> Option<[f64; 16]> {
        let a = self.animals.of(id)?;
        Some(self.space.npc_body(a.body)?.matrix())
    }

    /// Event 86 on the host's own copy: it is there at once
    /// (`sub_140107E50`), as fast as it was.
    pub(crate) fn put_animal(&mut self, id: u32, at: &[f64; 16]) {
        if let Some(body) = self.animals.of(id).map(|a| a.body) {
            self.space.place_ragdoll_bone(body, at);
        }
    }

    /// Event 80 `sync_object_physics` of an animal (`sub_14053D7D0`,
    /// `H[1]`), as recorded from the original: its way, its goal and what
    /// it is up to, never where it is.
    pub(crate) fn animal_blob(&self, id: u32) -> Option<Vec<u8>> {
        let a = self.animals.of(id)?;
        let mut out = Vec::with_capacity(40);
        for v in a.animal.heading {
            out.extend(v.to_le_bytes());
        }
        for v in a.animal.goal {
            out.extend(v.to_le_bytes());
        }
        out.extend(a.animal.state.to_le_bytes());
        Some(out)
    }
}
