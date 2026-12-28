//! The land animals the host walks (`sw_core::creature`): the bodies of
//! each creature among the objects near a player, its strides before the
//! step, and where it is after it. Addresses are those of v1.15.33.

use sw_core::creature::model::{self, Doing, Gait};
use sw_core::creature::{state, Creature, Crumb, Strides};
use sw_core::hash::IdMap;
use sw_core::skeleton::Skeleton;
use sw_core::space::npcs::{Build, CreatureBodies, SLACK};
use sw_core::space::BodyId;
use sw_proto::object::{Body as ObjectBody, Object};

use std::sync::Arc;

use super::by_id::Numbered;
use super::characters::{seat_frame, turn64};
use super::rooms::{shares, RoomId, Rooms};
use super::{Physics, SeatAt};
use crate::sensing::{SonarBody, CAPSULES, SPHERES};
use crate::vehicle::Vehicle;

/// The group and mask of a creature's look at somebody (`sub_1401053D0`).
const LOOKS: (i32, i32) = (127, 191);
/// How far before the carrier a creature is put down.
const PUT_DOWN: f32 = 0.5;

#[derive(Debug, Clone)]
pub(crate) struct Walker {
    /// The object's id.
    pub id: u32,
    pub bodies: CreatureBodies,
    build: Build,
    pub creature: Creature,
    /// Who carries it (`+1128`).
    pub carrier: Option<u32>,
    /// The seat it is in (`+1120`).
    pub seat: Option<SeatAt>,
    /// The compartment it was in at its last tick (`+948..+960`).
    inside: Option<RoomId>,
    /// The bones of its model and those of the one whose clips it plays,
    /// and how it moves them.
    bones: Option<[Arc<Skeleton>; 2]>,
    gait: Gait,
    /// The bodies a dead one fell apart into (`+864`), each with its share
    /// of the weight.
    limbs: Vec<(BodyId, f32)>,
    /// `+936`: its velocity at its last tick.
    speed: [f32; 3],
}

impl Numbered for Walker {
    fn number(&self) -> u32 {
        self.id
    }
}

impl Walker {
    /// Somebody carries it or it sits: its legs do not move it, nor does
    /// the water.
    pub fn held(&self) -> bool {
        self.carrier.is_some() || self.seat.is_some()
    }

    /// Its trunk's mass.
    pub fn weighs(&self) -> f32 {
        if self.held() || !self.limbs.is_empty() {
            SLACK
        } else {
            self.build.mass
        }
    }

    /// Its bodies as a sonar's ping meets them.
    pub(super) fn sonar_bodies(&self, lists: &mut [Vec<SonarBody>; 6]) {
        let foot = if self.weighs() == SLACK { 1e-8 } else { self.build.mass * 0.1 };
        lists[CAPSULES].push(SonarBody::Living(self.bodies.trunk, self.weighs()));
        lists[SPHERES].extend(self.bodies.feet.map(|id| SonarBody::Living(id, foot)));
        lists[CAPSULES].extend(self.limbs.iter().map(|(id, share)| SonarBody::Living(*id, share * self.build.mass)));
    }

    pub fn is(&self, body: BodyId) -> bool {
        self.bodies.trunk == body || self.bodies.feet.contains(&body) || self.limbs.iter().any(|(b, _)| *b == body)
    }
}

const IDENTITY: [f64; 16] = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

impl Physics {
    /// The creatures now near a player, each with its bodies: a new one
    /// gets them where it is, one no longer there loses them.
    pub(crate) fn keep_creatures(&mut self, objects: &[Object]) {
        if !self.creatures.is_empty() {
            let here: IdMap<()> = objects.iter().map(|o| (o.id as u32, ())).collect();
            let space = &mut self.space;
            self.creatures.retain(|c| {
                let keep = here.contains_key(&c.id);
                if !keep {
                    c.limbs.iter().for_each(|(b, _)| space.remove(*b));
                    space.remove_creature(c.bodies);
                }
                keep
            });
        }
        // Whoever carried one is gone.
        let dropped: Vec<u32> = self.creatures.iter().filter(|c| c.carrier.is_some_and(|by| self.stands(by).is_none())).map(|c| c.id).collect();
        for id in dropped {
            self.put_creature_down(id);
        }
        for object in objects {
            let ObjectBody::Creature { vitals, creature_type, scale } = &object.body else { continue };
            let id = object.id as u32;
            if self.creatures.place(id).is_some() {
                continue;
            }
            let Some(mut creature) = Creature::new(id, *creature_type, *scale, object.position()) else { continue };
            creature.alive = vitals.health > 0.0;
            self.want_ground(object.position());
            let (radius, length, mass, under) = creature.body();
            let lies = creature.breed.along == 3;
            let build = Build { radius, length, mass, under, apart: if lies { length * 0.5 } else { 0.0 }, lies };
            let bodies = self.space.add_creature(build, &object.transform);
            let clips = &model::MODELS[creature.model.clips_of as usize];
            let bones = self.creature_bones(creature.model.file).zip(self.creature_bones(clips.file)).map(|(own, clips)| [own, clips]);
            let gait = Gait::new(bones.as_ref().map(|b| &*b[1]));
            self.creatures.push(Walker { id, bodies, build, creature, carrier: None, seat: None, inside: None, bones, gait, limbs: Vec::new(), speed: [0.0; 3] });
        }
    }

    /// The bones of a model, read once from the game's files, a mod's in the
    /// place of the game's (`sub_1405A53E0`, `sub_140207100`: path kind 5).
    fn creature_bones(&mut self, file: &'static str) -> Option<Arc<Skeleton>> {
        let rom = self.rom.as_deref();
        let read = || Skeleton::parse(&std::fs::read(sw_core::mods::file(rom?, &format!("meshes/{file}.anim"))).ok()?).map(Arc::new);
        self.creature_bones.entry(file).or_insert_with(read).clone()
    }

    /// The start of its tick (`sub_14046C410`): a dead one that nobody has
    /// falls apart into its bones' bodies and goes where the first of them
    /// goes; one that lives again gets up from them.
    pub(crate) fn creature_lies(&mut self, walker: &mut Walker) {
        if walker.creature.alive != walker.limbs.is_empty() {
            if walker.creature.alive {
                self.drop_limbs(walker);
                self.space.slacken_creature(walker.bodies, walker.build, false);
            } else if !walker.held() {
                self.fall_apart(walker);
            }
        }
        let Some(first) = walker.limbs.first().and_then(|(b, _)| self.space.ragdoll_bone(*b)) else { return };
        let Some(b) = self.space.npc_body(walker.bodies.trunk) else { return };
        let mut there = b.matrix();
        let at = walker.creature.lies_at(b.position, [first.0[12], first.0[13], first.0[14]]);
        there[12..15].copy_from_slice(&at);
        self.space.move_creature(walker.bodies, walker.build, &there);
    }

    fn fall_apart(&mut self, walker: &mut Walker) {
        let (Some(frame), Some([own, clips])) = (self.animal_frame(walker.bodies.trunk), walker.bones.as_ref()) else { return };
        let root = walker.creature.model_at(&frame);
        let limbs = model::limbs(own, clips, &walker.gait, &root, walker.creature.size, walker.build.mass);
        for limb in &limbs {
            let body = self.space.add_creature_limb(limb, [root[12], root[13], root[14]], walker.speed);
            if let Some((from, frames, [swing, twist])) = limb.hangs {
                self.space.add_ragdoll_joint(walker.limbs[from].0, body, frames, swing, twist);
            }
            walker.limbs.push((body, limb.mass / walker.build.mass));
        }
        if !walker.limbs.is_empty() {
            self.space.lay_creature(walker.bodies);
        }
    }

    fn drop_limbs(&mut self, walker: &mut Walker) {
        for (body, _) in walker.limbs.drain(..) {
            self.space.remove(body);
        }
    }

    /// Picked up, it is one again (`sub_14064BE90`).
    pub(crate) fn gather_creature(&mut self, id: u32) {
        let Some(at) = self.creatures.place(id).filter(|at| !self.creatures[*at].limbs.is_empty()) else { return };
        let mut walker = self.creatures[at].clone();
        self.drop_limbs(&mut walker);
        self.creatures[at] = walker;
    }

    /// The mover `sub_14046DC50`: its bodies there, and those of a dead one
    /// after them.
    fn move_walker(&mut self, at: usize, there: &[f64; 16]) {
        let c = &self.creatures[at];
        self.space.move_creature(c.bodies, c.build, there);
        let Some((first, _)) = c.limbs.first().and_then(|(b, _)| self.space.ragdoll_bone(*b)) else { return };
        let Some(by) = c.creature.drags_limbs([there[12], there[13], there[14]], [first[12], first[13], first[14]]) else { return };
        for (body, _) in &c.limbs {
            if let Some((mut m, _)) = self.space.ragdoll_bone(*body) {
                (12..15).for_each(|k| m[k] += by[k - 12]);
                self.space.place_ragdoll_bone(*body, &m);
            }
        }
    }

    /// Where the bodies of a dead one are.
    #[cfg(test)]
    pub(crate) fn creature_limbs(&self, id: u32) -> Vec<[f64; 3]> {
        let limbs = self.creatures.of(id).map(|c| &c.limbs[..]).unwrap_or_default();
        limbs.iter().filter_map(|(b, _)| self.space.ragdoll_bone(*b).map(|(m, _)| [m[12], m[13], m[14]])).collect()
    }

    /// Where the creatures are, for the ground under them.
    pub(super) fn creature_places(&self) -> impl Iterator<Item = [f64; 3]> + '_ {
        self.creatures.iter().filter_map(|c| Some(self.space.npc_body(c.bodies.trunk)?.position))
    }

    /// The compartments of the vehicles, for the creatures' water; none
    /// where there are no creatures.
    pub(crate) fn creature_rooms(&self, vehicles: &[Vehicle]) -> Rooms {
        if self.creatures.is_empty() {
            Rooms::default()
        } else {
            self.rooms(vehicles)
        }
    }

    /// The water on a creature (`sub_140473A00`), into its next step.
    pub(crate) fn wet_creature(&mut self, vehicles: &[Vehicle], rooms: &Rooms, walker: &mut Walker) {
        let Some(frame) = self.animal_frame(walker.bodies.trunk) else { return };
        let (water, inside) = self.water_in(vehicles, rooms, frame.at);
        walker.inside = inside;
        let (force, [linear, angular]) = walker.creature.soak(&frame, water, inside.is_some());
        walker.creature.grounded = self.space.creature_grounded(walker.bodies);
        if !walker.held() && !walker.limbs.is_empty() {
            self.wet_limbs(walker);
        }
        walker.speed = frame.velocity;
        if walker.held() || !walker.limbs.is_empty() {
            return;
        }
        self.space.npc_damping(walker.bodies.trunk, linear, angular);
        if force != [0.0; 3] {
            self.space.npc_push(walker.bodies.trunk, force);
        }
    }

    /// The water on the bodies of a dead one, into its next step.
    fn wet_limbs(&mut self, walker: &Walker) {
        let state: Vec<_> = walker.limbs.iter().filter_map(|&(b, share)| Some((b, share, self.space.ragdoll_bone(b)?))).collect();
        let Some(first) = state.first().map(|(_, _, (_, v))| v.map(|v| v as f32)) else { return };
        let pushes = walker.creature.float_limbs(first, state.iter().map(|(_, share, (m, _))| (m[13], *share)));
        for ((body, ..), (force, rouse)) in state.into_iter().zip(pushes) {
            if force != [0.0; 3] {
                self.space.push_ragdoll_bone(body, force);
            }
            if rouse {
                self.space.npc_rouse(body);
            }
        }
    }

    /// Its clips' tick, after its legs' (`sub_14045CC90`): a dead one's only
    /// when it sits or is carried.
    pub(crate) fn creature_gait(&mut self, id: u32) {
        let Some(c) = self.creatures.of_mut(id).filter(|c| c.creature.alive || c.held()) else { return };
        let doing = Doing {
            pace: c.creature.pace,
            wet: c.creature.wet,
            carried: c.carrier.is_some(),
            petted: c.creature.state == state::PETTED,
            lies: c.seat.is_some_and(|s| s.pose == 3),
            sits: c.seat.is_some(),
            grounded: c.creature.grounded,
        };
        c.gait.tick(&doing, c.creature.model.steps);
    }

    /// The compartment a creature is in, its radiation (`+140`), and the
    /// shares of oxygen and carbon dioxide in its air.
    pub(crate) fn creature_air(&self, vehicles: &[Vehicle], id: u32) -> Option<((sw_core::hazards::Room, f32), [f32; 2])> {
        let room = self.creatures.of(id)?.inside?;
        let v = room.contents(vehicles)?;
        Some((((room.vehicle, room.index as u32), v.rad), shares(v)))
    }

    /// It breathes the air of the compartment it is in.
    pub(crate) fn creature_breathes(&self, vehicles: &mut [Vehicle], id: u32) {
        let Some(walker) = self.creatures.of(id).filter(|c| c.creature.breathes() && !c.creature.drowns()) else { return };
        if let Some(room) = walker.inside {
            room.breathe(vehicles);
        }
    }

    /// Event 20 on the host's own copy (`sub_1404A1500`): it is in the
    /// seat, fast to the vehicle's body, light and in nobody's way, with
    /// nothing in mind. In a bed it is first turned as the bed is in its
    /// vehicle, not as the vehicle is, the original's fault: the joint
    /// pulls it straight.
    pub(crate) fn seat_creature(&mut self, vehicles: &[Vehicle], id: u32, seat: &SeatAt) {
        let Some(at) = self.creatures.place(id) else { return };
        let c = &mut self.creatures[at];
        c.creature.set_state(state::IDLE);
        c.creature.stopped();
        c.speed = [0.0; 3];
        c.seat = Some(*seat);
        self.hold_in_seat(vehicles, at);
    }

    fn hold_in_seat(&mut self, vehicles: &[Vehicle], at: usize) {
        let c = &self.creatures[at];
        let (bodies, build, Some(seat)) = (c.bodies, c.build, c.seat) else { return };
        let by = c.creature.in_seat(seat.pose, seat.render);
        self.space.slacken_creature(bodies, build, true);
        self.space.turn_creature(bodies.trunk, [0.0; 3], [1.0; 3]);
        let lies = seat.pose == 3;
        let own_turn = if lies {
            let (sin, cos) = std::f32::consts::FRAC_PI_2.sin_cos();
            [1.0, 0.0, 0.0, 0.0, cos, sin, 0.0, -sin, cos]
        } else {
            [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        };
        let (Some((mut turn, place)), Some((body, frame))) = (self.place_in_seat(vehicles, &seat, by), self.seat_frame_on(vehicles, &seat, by, &own_turn)) else { return };
        if lies {
            turn = super::characters::mul3(&seat_frame(&seat).1, &own_turn).map(f64::from);
        }
        let mut there = IDENTITY;
        for (k, row) in turn.chunks(3).enumerate() {
            there[k * 4..k * 4 + 3].copy_from_slice(row);
        }
        there[12..15].copy_from_slice(&place);
        self.move_walker(at, &there);
        self.space.tie_animal(bodies.trunk, body, [IDENTITY, frame]);
        self.space.npc_velocity(bodies.trunk, [0.0; 3]);
    }

    /// Not the original's, whose bodies outlive a teleport and a break:
    /// where the bodies of a vehicle were made anew, whoever sits in it is
    /// tied to the new one.
    pub(crate) fn creatures_seated_again(&mut self, vehicles: &[Vehicle]) {
        for at in 0..self.creatures.len() {
            let c = &self.creatures[at];
            if c.seat.is_some() && !self.space.is_tied(c.bodies.trunk) {
                self.hold_in_seat(vehicles, at);
            }
        }
    }

    /// It gets up (`sub_1404A2290`): upright half its kind's length over
    /// where it was, 0.4 m more out of a harness, with the speed the seat
    /// has. Whether it sat.
    pub(crate) fn creature_gets_up(&mut self, vehicles: &[Vehicle], id: u32) -> bool {
        let Some(at) = self.creatures.place(id) else { return false };
        let Some(seat) = self.creatures[at].seat.take() else { return false };
        let (bodies, build, half) = (self.creatures[at].bodies, self.creatures[at].build, self.creatures[at].creature.breed.length * 0.5);
        let speed = self.seat_velocity(vehicles, &seat);
        self.space.untie_animal(bodies.trunk);
        let v = speed.unwrap_or([0.0; 3]);
        // One that lies in its limbs stays where they are.
        if let Some(b) = self.space.npc_body(bodies.trunk).filter(|_| self.creatures[at].limbs.is_empty()) {
            let mut there = IDENTITY;
            there[12] = f64::from(v[0] / 60.0) + b.position[0];
            there[13] = f64::from(half) + b.position[1] + f64::from(v[1] / 60.0) + if seat.pose == 4 { 0.4 } else { 0.0 };
            there[14] = f64::from(v[2] / 60.0) + b.position[2];
            self.move_walker(at, &there);
        }
        self.space.slacken_creature(bodies, build, false);
        if speed.is_some() {
            self.space.npc_velocity(bodies.trunk, v);
            self.space.npc_velocity(bodies.feet[0], v);
        }
        true
    }

    /// Its strides, into the next step (the end of `sub_140470700`).
    pub(crate) fn walk_creature(&mut self, bodies: CreatureBodies, s: &Strides) {
        self.space.turn_creature(bodies.trunk, s.spin, s.factor);
        for foot in bodies.feet {
            self.space.turn_creature(foot, s.feet, [s.feet_factor; 3]);
            if s.rouse {
                self.space.npc_rouse(foot);
            }
        }
        if let Some(push) = s.push {
            self.space.npc_push(bodies.trunk, push);
        }
    }

    /// A force on a creature's trunk for the next step, at a point counted
    /// from its centre.
    pub(crate) fn push_creature(&mut self, trunk: BodyId, force: [f32; 3], at: [f32; 3]) {
        self.space.npc_push_at(trunk, force, at);
    }

    /// Whom a look from one place to another meets first, if it is
    /// somebody.
    pub(crate) fn looks_at(&self, from: [f64; 3], to: [f64; 3]) -> Option<u32> {
        self.living(self.space.ray_first(from, to, LOOKS.0, LOOKS.1)?.body?)
    }

    /// The living things between two places, where each is met and the
    /// square of how far off that is (`sub_140105980`).
    pub(crate) fn living_between(&self, from: [f64; 3], to: [f64; 3]) -> Vec<(u32, [f64; 3], f32)> {
        let way: [f64; 3] = std::array::from_fn(|i| to[i] - from[i]);
        let long = way[0] * way[0] + way[1] * way[1] + way[2] * way[2];
        let hits = self.space.ray_all(from, to, super::animals::FEELS.0, super::animals::FEELS.1);
        hits.into_iter()
            .filter_map(|h| Some((self.living(h.body?)?, std::array::from_fn(|i| from[i] + way[i] * h.fraction), (long * h.fraction * h.fraction) as f32)))
            .collect()
    }

    pub(super) fn living(&self, body: BodyId) -> Option<u32> {
        let creature = || self.creatures.iter().find(|c| c.is(body)).map(|c| c.id);
        let animal = || self.animals.iter().find(|a| a.is(body)).map(|a| a.id);
        self.character_of(body).or_else(creature).or_else(animal)
    }

    /// Event 14 on the host's own copy (`sub_1404A12C0`): it hangs on its
    /// carrier, light and in nobody's way.
    pub(crate) fn carry_creature(&mut self, carrier: u32, id: u32) -> bool {
        let Some((by, ..)) = self.stands(carrier) else { return false };
        let Some(at) = self.creatures.place(id) else { return false };
        if self.creatures[at].carrier.is_some() || self.creatures.iter().any(|c| c.carrier == Some(carrier)) {
            return false;
        }
        self.creatures[at].carrier = Some(carrier);
        let (bodies, build) = (self.creatures[at].bodies, self.creatures[at].build);
        self.space.slacken_creature(bodies, build, true);
        self.space.tie_animal(bodies.trunk, by, [IDENTITY; 2]);
        true
    }

    /// It is let go of (`sub_1404A3A60`): put down half a metre before its
    /// carrier, who it was.
    pub(crate) fn put_creature_down(&mut self, id: u32) -> Option<u32> {
        let at = self.creatures.place(id)?;
        let carrier = self.creatures[at].carrier.take()?;
        let (bodies, build) = (self.creatures[at].bodies, self.creatures[at].build);
        self.space.untie_animal(bodies.trunk);
        if let Some((_, yaw, p)) = self.stands(carrier) {
            let mut place = IDENTITY;
            place[12..15].copy_from_slice(&[p[0] + f64::from(yaw.sin() * PUT_DOWN), p[1], p[2] + f64::from(yaw.cos() * PUT_DOWN)]);
            self.move_walker(at, &place);
        }
        self.space.slacken_creature(bodies, build, false);
        Some(carrier)
    }

    /// The place 0.8 m over what a character's middle is on or in: the
    /// first thing on the way from 0.8 m over it to 0.8 m under it, along
    /// its own height, that is nobody (0x140647850).
    pub(crate) fn ground_at_middle(&self, character: u32) -> Option<[f64; 3]> {
        const HALF: f64 = 0.800_000_011_920_929;
        let (standing, ..) = self.stands(character)?;
        let b = self.space.npc_body(standing)?;
        let up = sw_core::space::Space::up_of(b.turn);
        let [from, to] = [HALF, -HALF].map(|by| std::array::from_fn(|k| b.position[k] + up[k] * by));
        let mut hits = self.space.ray_all(from, to, 127, 255);
        hits.sort_by(|a, b| a.fraction.total_cmp(&b.fraction));
        let hit = hits.into_iter().find(|h| h.body.is_none_or(|b| self.living(b).is_none()))?;
        let at: [f64; 3] = std::array::from_fn(|k| from[k] + (to[k] - from[k]) * hit.fraction);
        Some([at[0], at[1] + HALF, at[2]])
    }

    /// Whom a character carries of the creatures.
    pub(crate) fn creature_on(&self, carrier: u32) -> Option<u32> {
        self.creatures.iter().find(|c| c.carrier == Some(carrier)).map(|c| c.id)
    }

    /// A character it has by the leg hangs at its mouth by one of its
    /// ragdoll's bodies (`sub_1404A3100`). Which one is the original's
    /// fault: the nearest to where the mouth is on the trunk, taken for a
    /// place in the world, so the nearest to the world's middle.
    pub(crate) fn tie_creature_to_character(&mut self, id: u32, character: u32) {
        let Some(at) = self.creatures.place(id) else { return };
        self.creatures[at].creature.holds = Some(character);
        self.npc_dragged(character, true);
        let trunk = self.creatures[at].bodies.trunk;
        let mouth = self.creatures[at].creature.mouth().map(f64::from);
        let far = |b: &BodyId| {
            let p = self.space.npc_body(*b).map_or([f64::MAX; 3], |b| b.position);
            (0..3).map(|i| (p[i] - mouth[i]).powi(2)).sum::<f64>()
        };
        let bones = self.ragdoll_of(character);
        let Some((which, &bone)) = bones.iter().enumerate().min_by(|a, b| far(a.1).total_cmp(&far(b.1))) else { return };
        let mut on_trunk = IDENTITY;
        on_trunk[12..15].copy_from_slice(&mouth);
        self.space.tie_animal(trunk, bone, [on_trunk, IDENTITY]);
        self.npc_hangs_by(character, which);
    }

    /// It lets go; the character it had.
    pub(crate) fn untie_creature(&mut self, id: u32) -> Option<u32> {
        let c = self.creatures.of_mut(id)?;
        let held = c.creature.holds.take()?;
        self.space.untie_animal(c.bodies.trunk);
        self.npc_hangs_by(held, 0);
        self.npc_dragged(held, false);
        Some(held)
    }

    /// Its mouth takes an object up (`sub_1404A2CE0`): it hangs there, and
    /// nobody else can take it. Whether it did.
    pub(crate) fn creature_takes(&mut self, id: u32, object: u32) -> bool {
        let Some(at) = self.creatures.place(id) else { return false };
        let Some(body) = self.movable_body(object).filter(|_| !self.object_is_held(object)) else { return false };
        let c = &self.creatures[at];
        let Some(b) = self.space.npc_body(c.bodies.trunk).filter(|_| c.creature.holds.is_none() && c.creature.carries.is_none()) else { return false };
        let (bodies, mouth) = (c.bodies, c.creature.mouth());
        let mut on_trunk = IDENTITY;
        on_trunk[12..15].copy_from_slice(&mouth.map(f64::from));
        self.creatures[at].creature.carries = Some(object);
        self.hold_object(object);
        self.put_movable(object, &sw_core::skeleton::mul64(&b.matrix(), &on_trunk));
        self.space.creature_ignores(bodies, body, true);
        self.space.tie_animal(bodies.trunk, body, [on_trunk, IDENTITY]);
        self.space.npc_rouse(body);
        true
    }

    /// It lets go of what it has in its mouth (`sub_1404A4520`).
    pub(crate) fn creature_drops(&mut self, id: u32) -> Option<u32> {
        let c = self.creatures.of_mut(id)?;
        let (object, bodies) = (c.creature.carries.take()?, c.bodies);
        self.space.untie_animal(bodies.trunk);
        if let Some(body) = self.movable_body(object) {
            self.space.creature_ignores(bodies, body, false);
        }
        self.release_object(object);
        Some(object)
    }

    /// Which creature has an object in its mouth (`movable+592`).
    pub(crate) fn mouth_with(&self, object: u32) -> Option<u32> {
        self.creatures.iter().find(|c| c.creature.carries == Some(object)).map(|c| c.id)
    }

    /// A jump after whom it follows: all its bodies 4 m/s up on the speed of
    /// its trunk.
    pub(crate) fn creature_jumps(&mut self, id: u32) {
        let Some(bodies) = self.creatures.of(id).map(|c| c.bodies) else { return };
        let Some(b) = self.space.npc_body(bodies.trunk) else { return };
        let v = b.velocity.map(|v| v as f32);
        for body in [bodies.feet[0], bodies.feet[1], bodies.trunk] {
            self.space.npc_velocity(body, [v[0] + 0.0, v[1] + 4.0, v[2] + 0.0]);
        }
    }

    /// The crumb a character leaves for a dog that follows it.
    pub(crate) fn crumb_of(&self, character: u32, last: Option<[f64; 3]>) -> Option<Crumb> {
        let (jump, on, at) = self.leaves_crumb(character, last)?;
        Some(Crumb { jump, on: on.map(|p| ((p.vehicle, p.body), p.position)), at })
    }

    /// After the step: what tells whether they stand is under them.
    pub(crate) fn creatures_stepped(&mut self) {
        for c in self.creatures.iter() {
            self.space.creature_ghost_follows(c.bodies, c.build);
        }
    }

    /// Where a creature is, as its object's matrix (`sub_14046EAF0`).
    pub(crate) fn creature_transform(&self, id: u32) -> Option<[f64; 16]> {
        let c = self.creatures.of(id)?;
        Some(self.space.npc_body(c.bodies.trunk)?.matrix())
    }

    /// The vehicle and its body a creature stands on, and its place in the
    /// frame of what it touches (`+1036..+1064`, 0x14046C410).
    pub(crate) fn creature_stands_on(&self, c: &Walker) -> Option<(u32, u32, [f32; 3])> {
        let under = self.space.creature_stands_on(c.bodies)?;
        let of_piece = || self.piece_of_id(under).and_then(|(at, piece)| Some((at, self.bodies_of(at, piece).next()?)));
        let (at, body) = self.owner_of_part(under).or_else(of_piece)?;
        let (centre, turn) = self.space.pose64(under)?;
        let p = self.space.npc_body(c.bodies.trunk)?.position;
        let [x, y, z, w] = turn;
        let local = turn64([-x, -y, -z, w], [0, 1, 2].map(|k| p[k] - centre[k]));
        Some((self.bodies[at].vehicle, body, local.map(|v| v as f32)))
    }

    /// Where a creature is and how fast it moves (`+104`, `+936`).
    pub(crate) fn creature_moves(&self, id: u32) -> Option<([f64; 3], [f64; 3])> {
        let c = self.creatures.of(id)?;
        self.space.npc_body(c.bodies.trunk).map(|b| (b.position, b.velocity))
    }

    /// Event 86 on the host's own copy: it is there at once.
    pub(crate) fn put_creature(&mut self, id: u32, at: &[f64; 16]) {
        if let Some(place) = self.creatures.place(id) {
            self.move_walker(place, at);
        }
    }
}
