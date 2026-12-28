//! What the vehicles' sensors that look at the world are told of it
//! (`sw_core::logic::sensor`), over the server's physics.
//!
//! [`Board`] is what is the same for every vehicle in a tick: the clock,
//! where the players are, the bodies a radar can see (collected once a
//! tick, and only when some vehicle has a radar), and what sensors leave
//! for each other. Laser spots and the radios' records reach the others at
//! the end of the same tick (`crate::physics::late`), as in the original;
//! active transponders and radar contacts, which the original passes on
//! within its tick, are seen one tick later. Every radar contact is also an event 148
//! to every peer ([`Board::take_reports`]), so that the players' copies
//! of the radar detectors go on as the server's do. What sonars hear and
//! what their pings come back from is collected before the vehicles' ticks,
//! when some vehicle has a sonar. [`Looking`] is that board as one vehicle
//! asks it, with the rays of its sensors cast into the [`Space`].
//!
//! The weather is the session's (`crate::weather`), copied onto the board
//! each tick.

use std::cell::{Cell, RefCell};

use sw_core::logic::audio::{clearness, Said, Voice};
use sw_core::logic::screens::Wish;
use sw_core::logic::sensor::{Clock, Field, Hit, LaserSpot, Person, Sensing, Sight, SonarSource, Target, Unloaded};
use sw_core::world_fire::Chaff;
use sw_core::logic::signal::{self, Heard, RadioKey, RadioRecord};
use sw_core::space::{BodyId, Space};
use sw_core::weather::Weather;

#[derive(Debug, Default)]
pub struct Board {
    pub clock: Clock,
    /// What the world's clock ran ahead of the ticks while everybody slept
    /// (`session::sleep`); 0 in the replays.
    pub slept: u32,
    /// Whether everybody sleeps, so what the parts charge by the clock's
    /// rate goes 400 times faster (`session::sleep`).
    pub asleep: bool,
    /// The weather, as the session has it this tick.
    pub weather: Weather,
    /// The game's settings the vehicles' parts read, as the session has
    /// them this tick.
    pub rules: sw_core::drive::Rules,
    /// Where the players are.
    pub people: Vec<[f64; 3]>,
    /// The characters with bodies, for the player sensors; kept up only
    /// while a vehicle has one (`Physics::collect_persons`).
    pub persons: Vec<Person>,
    /// The characters' bodies and whose they are, kept up with `targets`.
    pub person_bodies: Vec<(BodyId, u32)>,
    /// The bodies a radar can see, this tick.
    pub targets: Vec<Target>,
    /// The world's chaff clouds (the manager's list `+248`), as the
    /// session has them this tick: what the advanced radars see besides
    /// the bodies.
    pub chaff: Vec<Chaff>,
    /// The vehicles that are not loaded (the manager's list `+744`), only
    /// while something could look for them.
    pub unloaded: Vec<Unloaded>,
    /// What makes noise this tick (the manager's list `+768`): the
    /// explosions since the tick before, then all vehicles' step A.
    pub sonar_sources: Vec<SonarSource>,
    /// The explosions the next tick's sonars hear.
    pub blasts: Vec<SonarSource>,
    /// What a sonar's ping can come back from, by the kind of shape as the
    /// original goes through its lists: boxes, capsules, compounds, convex
    /// meshes, cylinders, spheres.
    pub sonar_bodies: [Vec<SonarBody>; 6],
    /// Every rigid body of a vehicle, its parts' too, and the vehicle's
    /// id: what the owner record of its object (`obj+192`) holds at `+4`.
    pub owners: sw_core::hash::HashMap<BodyId, u32>,
    /// What reactors and fires do to the places around them.
    pub hazards: sw_core::hazards::Hazards,
    /// The world's fish, by id, in the manager's order.
    pub fish: Vec<(u32, [f64; 3])>,
    /// The radiation that went out through open doors, and where: the next
    /// tick's contaminated places have it, as what the fuel rods lost
    /// (`Physics::collect_hazards`).
    pub(crate) leaked: RefCell<Vec<([f64; 3], f32)>>,
    /// The laser spots of this tick, for the late pass.
    pub(crate) spots: Vec<LaserSpot>,
    transponders: Vec<[f64; 3]>,
    /// The transponders of vehicles that are not loaded: where the parts of
    /// one sent when it was let go, or where the vehicle was when an addon
    /// gave it one.
    beacons: Vec<(u32, [f64; 3])>,
    pinged: Vec<u32>,
    pub(crate) next_spots: RefCell<Vec<LaserSpot>>,
    next_transponders: RefCell<Vec<(u32, [f64; 3])>>,
    next_pinged: RefCell<Vec<u32>>,
    /// Every report of a vehicle by a radar this tick, in the order the
    /// radars made them, one for each (a vehicle reported twice is in it
    /// twice): each is an event 148 to every peer.
    reports: RefCell<Vec<u32>>,
    /// What the radios left this tick, and what each receiver got of it
    /// (`sw_core::logic::signal::match_radios`).
    pub(crate) radios: RefCell<Vec<RadioRecord>>,
    pub(crate) heard: Vec<(RadioKey, Heard)>,
    /// The players' handheld radios, for the next matching.
    pub(crate) on_foot: Vec<RadioRecord>,
    /// Who talks, and what the radios sent as they were matched.
    pub said: Said,
    next_voices: RefCell<Vec<(RadioKey, Voice)>>,
    /// The pictures of others that screens showed last tick
    /// (`physics::pictures`).
    pub wishes: Vec<Wish>,
    next_wishes: RefCell<Vec<Wish>>,
    /// The world's rails (`sw_core::rail`), once built.
    pub rails: sw_core::rail::Rails,
    /// The oil on the sea, lent by the session for the vehicles' tick, and
    /// what they let out in it: the place, how much, whose. The original's
    /// vehicles put it in at once; here it goes in after all have ticked.
    pub spill: sw_core::oil_spill::OilSpill,
    spilt: RefCell<Vec<([f64; 3], f32, u32)>>,
    /// What the volcanoes smoke (the manager's list `+720`).
    pub smoke: Vec<sw_core::volcano::Smoke>,
}

/// A body a sonar's ping can come back from.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SonarBody {
    /// One whose owner is of kind 1: its vehicle's sonars pass it.
    Of(u32, BodyId),
    /// One of any other owner, or a rotor's blades (kind 5).
    Other(BodyId),
    /// A character's, an animal's or a creature's, with its mass.
    Living(BodyId, f32),
    /// A fish, by its place.
    Fish(u32, [f64; 3]),
}

/// The indices of [`Board::sonar_bodies`].
pub const BOXES: usize = 0;
pub const CAPSULES: usize = 1;
pub const COMPOUNDS: usize = 2;
pub const CYLINDERS: usize = 4;
pub const SPHERES: usize = 5;

/// A fish's mass (`sub_140478660`), and what tells its key from a body's.
const FISH_MASS: f32 = 10.0;
const FISH_KEY: u64 = 1 << 63;

impl Board {
    /// A new tick: what the sensors left last tick is what they see now.
    pub fn turn(&mut self, elapsed: u32) {
        self.clock.elapsed = elapsed.wrapping_add(self.slept);
        self.sonar_sources.clear();
        self.sonar_sources.append(&mut self.blasts);
        std::mem::swap(&mut self.pinged, self.next_pinged.get_mut());
        self.next_spots.get_mut().clear();
        self.transponders.clear();
        self.transponders.extend(self.next_transponders.get_mut().drain(..).chain(self.beacons.iter().copied()).map(|(_, at)| at));
        self.next_pinged.get_mut().clear();
        self.reports.get_mut().clear();
        self.radios.get_mut().clear();
        std::mem::swap(&mut self.wishes, self.next_wishes.get_mut());
        self.next_wishes.get_mut().clear();
    }

    /// What the radios send is on the air, for those that are matched now.
    pub(crate) fn put_on_air(&mut self) {
        std::mem::swap(&mut self.said.on_air, self.next_voices.get_mut());
        self.next_voices.get_mut().clear();
    }

    /// The radio this one hears.
    pub fn hears(&self, key: RadioKey) -> Option<RadioKey> {
        signal::find(&self.heard, key).map(|h| h.from)
    }

    /// A player's handheld radio among the others: what it is and whose
    /// voice it sends, for the next matching; what it hears, by the last.
    pub fn handheld(&mut self, record: RadioRecord, voice: Option<Voice>) -> Option<Voice> {
        let hears = !record.transmitting;
        let key = record.key;
        self.on_foot.push(record);
        if let Some(voice) = voice {
            self.next_voices.get_mut().push((key, voice));
        }
        let heard = signal::find(&self.heard, key).filter(|_| hears)?;
        let (_, voice) = self.said.on_air.iter().find(|(from, _)| *from == heard.from)?;
        Some(Voice { quality: voice.quality * clearness(heard.strength), ..voice.clone() })
    }

    /// The rate of the world's clock (`world+766160`).
    pub fn clock_rate(&self) -> u32 {
        if self.asleep {
            crate::session::SLEEPING_RATE
        } else {
            1
        }
    }

    /// What a vehicle's sensors left, after its tick: appended in the
    /// order of the vehicles, as each would have put it on the board
    /// itself (a vehicle reported twice is in the list once, where it was
    /// first reported).
    pub fn take_in(&self, left: Left) {
        self.next_spots.borrow_mut().extend(left.spots.into_inner());
        self.next_transponders.borrow_mut().extend(left.transponders.into_inner());
        let mut pinged = self.next_pinged.borrow_mut();
        for vehicle in left.pinged.into_inner() {
            if !pinged.contains(&vehicle) {
                pinged.push(vehicle);
            }
        }
        drop(pinged);
        self.reports.borrow_mut().extend(left.reports.into_inner());
        self.radios.borrow_mut().extend(left.radios.into_inner());
        self.next_voices.borrow_mut().extend(left.voices.into_inner());
        self.next_wishes.borrow_mut().extend(left.wishes.into_inner());
        self.spilt.borrow_mut().extend(left.spilt.into_inner());
        self.leaked.borrow_mut().extend(left.leaked.into_inner());
    }

    /// The oil back as the vehicles' tick left it.
    pub fn give_back_spill(&mut self) -> sw_core::oil_spill::OilSpill {
        for (at, amount, vehicle) in self.spilt.get_mut().drain(..) {
            self.spill.add(at, amount, vehicle as i32);
        }
        std::mem::take(&mut self.spill)
    }

    /// A vehicle that is not loaded sends from `at`: an addon gave it a
    /// transponder (`server.setVehicleTransponder`, v1.15.33
    /// `sub_1405FFF10`; a vehicle component with one, `sub_140600D70`).
    pub fn put_beacon(&mut self, vehicle: u32, at: [f64; 3]) {
        self.beacons.push((vehicle, at));
    }

    /// A vehicle is let go: the transponders that sent stay where they
    /// were. (The main loop, `sub_140702510`:1588-1690, drops the entries
    /// no part holds only of vehicles that are loaded or are no more.)
    pub fn keep_beacons(&mut self, vehicle: u32) {
        let beacons = &mut self.beacons;
        self.next_transponders.get_mut().retain(|&(id, at)| {
            if id == vehicle {
                beacons.push((id, at));
            }
            id != vehicle
        });
    }

    /// A vehicle is loaded (`sub_140421620`:151-175) or is no more: its
    /// beacons go. The flag of `setVehicleTransponder` is read by nothing.
    pub fn drop_beacons(&mut self, vehicle: u32) {
        self.beacons.retain(|(id, _)| *id != vehicle);
    }

    /// Where the transponders are that locators hear this tick, those of
    /// the vehicles' parts and the beacons.
    pub fn transponders(&self) -> &[[f64; 3]] {
        &self.transponders
    }

    /// The laser spots of this tick, once every vehicle ticked: what the
    /// laser seekers see (`sw_core::logic::seeker`).
    pub fn spots_left(&self) -> std::cell::Ref<'_, Vec<LaserSpot>> {
        self.next_spots.borrow()
    }

    /// The reports of vehicles by radars this tick, taken off the board:
    /// what the session tells every peer as event 148
    /// (`activate_radar_detector`).
    pub fn take_reports(&mut self) -> Vec<u32> {
        std::mem::take(self.reports.get_mut())
    }

    /// How many radios there were this tick, and how many of them heard
    /// one.
    pub fn radio_counts(&self) -> (usize, usize) {
        (self.radios.borrow().len(), self.heard.len())
    }

    /// Whether a radar reported the vehicle last tick.
    pub fn was_pinged(&self, vehicle: u32) -> bool {
        self.pinged.contains(&vehicle)
    }
}

/// The world as one vehicle's sensors ask it.
pub struct Looking<'a> {
    pub space: &'a Space,
    pub board: &'a Board,
    /// The vehicle's own bodies, its parts' too, its pieces first.
    pub own: &'a [BodyId],
    /// Which piece each body of the vehicle's document is.
    pub piece_of: &'a [usize],
    pub vehicle: u32,
    /// The last wind asked for, by the bits of the place: every part of a
    /// body asks at the body's frame, and the weather cannot change while
    /// the board is lent to this vehicle's tick.
    pub wind_seen: Cell<Option<([u64; 3], [f32; 3])>>,
    /// What this vehicle's sensors leave for the next tick, put on the
    /// board after its tick, in the vehicles' order ([Board::take_in]).
    pub out: Left,
}

/// What one vehicle's sensors left in a tick: laser spots, transponders,
/// the vehicles its radars reported, its radios.
#[derive(Debug, Default)]
pub struct Left {
    /// The segments the vehicle's sensors' rays went along (a ray its whole
    /// length, a sight to its target's centre), for `Physics::tick_batch`
    /// to hold against what vehicles before it moved; not put on the board.
    pub(crate) rays: RefCell<Vec<([f64; 3], [f64; 3])>>,
    spots: RefCell<Vec<LaserSpot>>,
    transponders: RefCell<Vec<(u32, [f64; 3])>>,
    pinged: RefCell<Vec<u32>>,
    reports: RefCell<Vec<u32>>,
    radios: RefCell<Vec<RadioRecord>>,
    voices: RefCell<Vec<(RadioKey, Voice)>>,
    wishes: RefCell<Vec<Wish>>,
    spilt: RefCell<Vec<([f64; 3], f32, u32)>>,
    leaked: RefCell<Vec<([f64; 3], f32)>>,
}

impl Looking<'_> {
    /// What the segment meets, group 127 and mask 255, its hits walked by
    /// their f32 squared distance as 0x140105980 sorts them: the first, or
    /// with `last` the last, that is not of the body `past`. Rapier has
    /// neither those filters nor a ray that leaves the shape it starts in,
    /// so there the vehicle's own bodies are passed as before.
    fn walk(&self, from: [f64; 3], to: [f64; 3], past: Option<BodyId>, last: bool) -> Option<[f64; 3]> {
        if !self.space.is_bullet() {
            let d = [0, 1, 2].map(|k| to[k] - from[k]);
            let length = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            return self.ray(from, d, length).map(|hit| [0, 1, 2].map(|k| from[k] + d[k] / length * hit.distance));
        }
        self.out.rays.borrow_mut().push((from, to));
        let mut found: Option<(f32, [f64; 3])> = None;
        for hit in self.space.ray_solid(from, to, 127, 255) {
            if past.is_some() && hit.body == past {
                continue;
            }
            let point = [0, 1, 2].map(|k| (to[k] - from[k]) * hit.fraction + from[k]);
            let d = [0, 1, 2].map(|k| point[k] - from[k]);
            let far = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) as f32;
            if found.map_or(true, |(best, _)| if last { far >= best } else { far < best }) {
                found = Some((far, point));
            }
        }
        found.map(|(_, point)| point)
    }
}

impl Sensing for Looking<'_> {
    fn oil_spill(&self, at: [f64; 3]) -> f32 {
        self.board.spill.at(at)
    }

    fn spill_oil(&self, at: [f64; 3], amount: f32) {
        self.out.spilt.borrow_mut().push((at, amount, self.vehicle));
    }

    fn contaminate(&self, at: [f64; 3], amount: f32) {
        self.out.leaked.borrow_mut().push((at, amount));
    }

    fn rail_junction(&self, at: [f64; 3], radius: f32) -> Option<u32> {
        self.board.rails.nearest_junction(at, radius)
    }

    fn vehicle(&self) -> u32 {
        self.vehicle
    }

    fn clock(&self) -> Clock {
        self.board.clock
    }

    fn clock_rate(&self) -> u32 {
        self.board.clock_rate()
    }

    fn weather_field(&self, x: f64, z: f64) -> Field {
        self.board.weather.field(x, z)
    }

    fn weather_here(&self, x: f64, z: f64) -> Field {
        self.board.weather.overridden(x, z)
    }

    fn wind(&self, at: [f64; 3]) -> [f32; 3] {
        let key = at.map(f64::to_bits);
        if let Some((_, wind)) = self.wind_seen.get().filter(|(seen, _)| *seen == key) {
            return wind;
        }
        // The bodies' wind is of the weather as the world step found it,
        // before the weather's tick (`Space::set_weather`), when the
        // session gave one; else of the board's.
        let wind = self.space.weather().unwrap_or(&self.board.weather).wind_at(at);
        self.wind_seen.set(Some((key, wind)));
        wind
    }

    fn water_height(&self, x: f64, z: f64) -> f64 {
        self.space.water_height(x, z)
    }

    fn ray(&self, from: [f64; 3], direction: [f64; 3], length: f64) -> Option<Hit> {
        let size = (direction[0] * direction[0] + direction[1] * direction[1] + direction[2] * direction[2]).sqrt();
        if size > 0.0 && size.is_finite() && length > 0.0 {
            self.out.rays.borrow_mut().push((from, [0, 1, 2].map(|k| from[k] + direction[k] / size * length)));
        }
        let hit = self.space.cast_ray_past(from, direction, length, self.own)?;
        let vehicle = hit.body.and_then(|body| self.board.owners.get(&body).copied());
        Some(Hit { distance: hit.distance, vehicle })
    }

    fn meets(&self, from: [f64; 3], to: [f64; 3]) -> Option<[f64; 3]> {
        self.walk(from, to, None, false)
    }

    fn meets_past(&self, on: u32, from: [f64; 3], to: [f64; 3], last: bool) -> Option<[f64; 3]> {
        let piece = self.piece_of.get(on as usize).copied().unwrap_or(0);
        self.walk(from, to, self.own.get(piece).copied(), last)
    }

    fn hides(&self, from: [f64; 3], to: [f64; 3]) -> bool {
        if !self.space.is_bullet() {
            return self.meets(from, to).is_some();
        }
        self.out.rays.borrow_mut().push((from, to));
        !self.space.ray_all(from, to, 127, 255).is_empty()
    }

    fn heat(&self, at: [f64; 3], room: Option<u32>) -> (f32, f32) {
        self.board.hazards.heat(at, room.map(|room| (self.vehicle, room)))
    }

    fn radiation_in(&self, at: [f64; 3], room: Option<(u32, f32)>) -> f32 {
        self.board.hazards.radiation(at, room.map(|(room, own)| ((self.vehicle, room), own)))
    }

    fn targets(&self) -> &[Target] {
        &self.board.targets
    }

    fn chaff(&self) -> &[Chaff] {
        &self.board.chaff
    }

    /// Every hit of the segment to the target's centre of mass, group 127
    /// and mask 255, nearest first (`sub_1400F4BF0` sorts them by their
    /// squared distance), as `sub_1402CCBE0` and `sub_1402D7680` case 0x32
    /// walk them. Under rapier, the one ray of [`Sensing::sees`].
    fn sees(&self, from: [f64; 3], target: &Target, sight: Sight) -> bool {
        if !self.space.is_bullet() {
            let d = [0, 1, 2].map(|k| target.centre[k] - from[k]);
            let length = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            if !(length > 0.0) {
                return sight.unhit;
            }
            return match self.ray(from, d.map(|v| v / length), length) {
                None => sight.unhit,
                Some(hit) => hit.vehicle == Some(target.vehicle),
            };
        }
        self.out.rays.borrow_mut().push((from, target.centre));
        let mut hits = self.space.ray_all(from, target.centre, 127, 255);
        if hits.is_empty() {
            return sight.unhit;
        }
        hits.sort_by(|a, b| a.fraction.total_cmp(&b.fraction));
        for hit in hits {
            let Some(body) = hit.body.filter(|_| !hit.ground) else { return false };
            // The target itself. (A disc or a ski shares its body's owner
            // record in the original, which here is not told apart.)
            if body.key() == target.key {
                return true;
            }
            // Something with no owner: the ground; or a character, whose
            // three bodies have one owner, of no vehicle: seen if it is the
            // one looked for, else in the way.
            let Some(&vehicle) = self.board.owners.get(&body) else {
                let person = |key: u64| self.board.person_bodies.iter().find(|(b, _)| b.key() == key).map(|&(_, id)| id);
                return person(body.key()).is_some_and(|id| person(target.key) == Some(id));
            };
            // The radar's own vehicle is passed; the advanced radar also
            // passes the target vehicle's other bodies.
            let own = self.vehicle != 0 && vehicle == self.vehicle;
            let theirs = sight.pass_target_vehicle && target.vehicle != 0 && vehicle == target.vehicle;
            if !(own || theirs) {
                return false;
            }
        }
        true
    }

    fn people(&self) -> &[[f64; 3]] {
        &self.board.people
    }

    fn unloaded(&self) -> &[Unloaded] {
        &self.board.unloaded
    }

    fn persons(&self) -> &[Person] {
        &self.board.persons
    }

    fn sonar_sources(&self) -> &[SonarSource] {
        &self.board.sonar_sources
    }

    fn sonar_targets(&self, each: &mut dyn FnMut(&Target)) {
        for body in self.board.sonar_bodies.iter().flatten() {
            let (id, vehicle, mass) = match *body {
                SonarBody::Of(vehicle, id) => (id, vehicle, None),
                SonarBody::Other(id) => (id, 0, None),
                SonarBody::Living(id, mass) => (id, 0, Some(mass)),
                SonarBody::Fish(id, centre) => {
                    let (under, over) = Target::reaching(centre[1], centre[1]);
                    each(&Target { vehicle: 0, key: FISH_KEY | u64::from(id), centre, mass: FISH_MASS, under, over });
                    continue;
                }
            };
            let Some(f) = self.space.frame(id) else { continue };
            let [below, above] = Target::REACH;
            let (under, over) = self.space.reaches(id, below, above).unwrap_or_else(|| Target::reaching(f.centre[1], f.centre[1]));
            // The host's own living things are where Bullet has them.
            let centre = mass.and_then(|_| self.space.npc_body(id)).map_or(f.centre, |b| b.position);
            each(&Target { vehicle, key: id.key(), centre, mass: mass.unwrap_or(f.mass as f32), under, over });
        }
    }

    fn body_low(&self, key: u64) -> Option<f64> {
        if key & FISH_KEY != 0 {
            // UNVERIFIED: how far its box reaches below its place is left
            // out.
            return self.fish_position(key as u32).map(|at| at[1]);
        }
        BodyId::of_key(key).and_then(|id| self.space.bounds(id)).map(|(low, _)| low[1])
    }

    /// Every hit's owner has to be there and not of kind 0: the ground's
    /// has none. (A ghost here is a wheel's or a character's, of an owner.)
    /// Under rapier, the first hit past the vehicle's own bodies.
    fn sonar_path_clear(&self, from: [f64; 3], to: [f64; 3]) -> bool {
        self.out.rays.borrow_mut().push((from, to));
        if self.space.is_bullet() {
            return self.space.ray_all(from, to, 127, 255).iter().all(|hit| !hit.ground);
        }
        let d = [0, 1, 2].map(|k| to[k] - from[k]);
        let length = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if !(length > 0.0) {
            return true;
        }
        self.space.cast_ray_past(from, d.map(|v| v / length), length, self.own).map_or(true, |hit| hit.body.is_some())
    }

    fn nearest(&self, from: [f64; 3], to: [f64; 3]) -> Option<f64> {
        self.out.rays.borrow_mut().push((from, to));
        let d = [0, 1, 2].map(|k| to[k] - from[k]);
        let length = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if !(length > 0.0) {
            return None;
        }
        if self.space.is_bullet() {
            let hits = self.space.ray_all(from, to, 127, 255);
            return hits.iter().map(|hit| hit.fraction * length).min_by(f64::total_cmp);
        }
        self.space.cast_ray_past(from, d.map(|v| v / length), length, &[]).map(|hit| hit.distance)
    }

    fn fish_near(&self, at: [f64; 3], radius: f32) -> Vec<u32> {
        sw_core::fish::within(self.board.fish.iter().copied(), at, radius)
    }

    fn fish_position(&self, id: u32) -> Option<[f64; 3]> {
        self.board.fish.iter().find(|(i, _)| *i == id).map(|(_, at)| *at)
    }

    fn transponders(&self) -> &[[f64; 3]] {
        &self.board.transponders
    }

    fn laser_spots(&self) -> &[LaserSpot] {
        &self.board.spots
    }

    fn put_laser_spot(&self, spot: LaserSpot) {
        self.out.spots.borrow_mut().push(spot);
    }

    fn put_transponder(&self, at: [f64; 3]) {
        self.out.transponders.borrow_mut().push((self.vehicle, at));
    }

    fn radar_contact(&self, vehicle: u32) {
        self.out.reports.borrow_mut().push(vehicle);
        let mut pinged = self.out.pinged.borrow_mut();
        if !pinged.contains(&vehicle) {
            pinged.push(vehicle);
        }
    }

    fn pinged(&self) -> bool {
        self.board.was_pinged(self.vehicle)
    }

    fn put_radio(&self, record: RadioRecord) {
        self.out.radios.borrow_mut().push(record);
    }

    fn heard(&self, key: RadioKey) -> Option<Heard> {
        signal::find(&self.board.heard, key)
    }

    fn said(&self) -> &Said {
        &self.board.said
    }

    fn put_voice(&self, radio: RadioKey, voice: Voice) {
        self.out.voices.borrow_mut().push((radio, voice));
    }

    fn put_wish(&self, wish: Wish) {
        self.out.wishes.borrow_mut().push(wish);
    }

    fn smoke(&self, at: [f64; 3]) -> f32 {
        if self.board.smoke.is_empty() {
            return 0.0;
        }
        sw_core::volcano::smoke_at(&self.board.smoke, at)
    }
}

#[cfg(test)]
mod around_tests;

#[cfg(test)]
mod tests {
    use crate::physics::tests::floored;
    use crate::physics::Physics;
    use crate::vehicle::{Definition, Vehicle};
    use sw_core::definition::{Catalog, ComponentDefinition, LogicNode, Voxel};
    use sw_core::logic::gate::Gate;
    use sw_core::logic::Logic;
    use sw_proto::Transform;

    pub(super) fn catalog() -> Catalog {
        let cell = || vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
        let node = |is_output, kind| LogicNode { is_output, kind, position: [0; 3] };
        let mut catalog = Catalog::empty();
        catalog.insert("01_block", ComponentDefinition { class: 0, mass: 100.0, voxels: cell(), ..Default::default() });
        let mut sensor = |name: &str, gate: u32, nodes: Vec<LogicNode>, set: &dyn Fn(&mut ComponentDefinition)| {
            let orientations = vec![0; nodes.len()];
            let mut d = ComponentDefinition { class: 16, mass: 1.0, voxels: cell(), logic_gate_type: gate, nodes, node_orientations: orientations, ..Default::default() };
            set(&mut d);
            catalog.insert(name, d);
        };
        sensor("distance_sensor", 23, vec![node(true, 1)], &|d| d.drive.constraint_pos_parent = [0.0, 0.125, 0.0]);
        let radar_nodes = vec![node(false, 1), node(false, 1), node(true, 1), node(true, 1), node(true, 1), node(true, 0)];
        sensor("radar", 50, radar_nodes, &|d| d.radar_range = 5000.0);
        sensor("radar_detector", 56, vec![node(true, 0)], &|_| {});
        sensor("sonar_jammer", 60, vec![node(false, 0), node(false, 4)], &|_| {});
        sensor("wind_sensor", 41, vec![node(true, 1), node(true, 1)], &|_| {});
        sensor("rain_sensor", 40, vec![node(true, 1)], &|_| {});
        sensor("altimeter", 18, vec![node(true, 1)], &|_| {});
        catalog.insert("sonar", ComponentDefinition {
            class: 57,
            mass: 1.0,
            voxels: cell(),
            nodes: vec![node(false, 0), node(false, 0), node(true, 5), node(true, 5)],
            node_orientations: vec![0; 4],
            radar_range: 750.0,
            ..Default::default()
        });
        catalog
    }

    /// The manager's acoustic list is filled from every vehicle's previous
    /// step-B flag before any step B runs, and cleared at the next tick.
    #[test]
    fn sonar_jammer_sources_live_for_one_tick_from_previous_flags() {
        // Collected for the one sonar there is, while it is switched on.
        let mut physics = Physics::new(None, []);
        let mut catalog = catalog();
        let jammer = "<c d=\"sonar_jammer\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"2\" y=\"1\" z=\"-3\"/></o></c>";
        let mut vehicles = vec![
            vehicle(&mut catalog, 1, [10.0, 20.0, 30.0], true, jammer),
            vehicle(&mut catalog, 2, [-30.0, 20.0, 50.0], true, jammer),
            vehicle(&mut catalog, 3, [0.0, 90.0, 0.0], true, "<c d=\"sonar\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp y=\"2\"/></o></c>"),
        ];
        for v in &mut vehicles {
            assert!(physics.add(v));
            let logic = v.logic.as_mut().unwrap();
            if logic.sonars() {
                let switch = logic.misc().list[0].places[0] as usize;
                logic.values_mut().0[switch] = true;
                continue;
            }
            let input = gate(logic, 60).bools as usize;
            logic.values_mut().0[input] = true;
        }
        physics.tick_logic(&mut vehicles, 1);
        assert!(physics.board_mut().sonar_sources.is_empty());
        assert!(vehicles[..2].iter().all(|v| gate(v.logic.as_ref().unwrap(), 60).jamming));
        physics.tick_logic(&mut vehicles, 2);
        let sources = &physics.board_mut().sonar_sources;
        assert_eq!(sources.len(), 2);
        assert_eq!(sources.iter().map(|s| s.strength).collect::<Vec<_>>(), [170.0, 170.0]);
        for (source, expected) in sources.iter().zip([[10.5, 20.25, 29.25], [-29.5, 20.25, 49.25]]) {
            assert!(source.at.iter().zip(expected).all(|(a, b)| (a - b).abs() < 0.000001), "{source:?} != {expected:?}");
        }
        let logic = vehicles[0].logic.as_mut().unwrap();
        let input = gate(logic, 60).bools as usize;
        logic.values_mut().0[input] = false;
        vehicles[1].logic.as_mut().unwrap().damage_mut().set(0, 9, 1);
        physics.tick_logic(&mut vehicles, 3);
        assert_eq!(physics.board_mut().sonar_sources.len(), 2);
        assert!(vehicles[..2].iter().all(|v| !gate(v.logic.as_ref().unwrap(), 60).jamming));
        physics.tick_logic(&mut vehicles, 4);
        assert!(physics.board_mut().sonar_sources.is_empty());
        // One that is off, or pings, does not listen: nothing is collected,
        // but for the ping, once, the bodies. Its last ping is in the list
        // the first time it listens again.
        vehicles[0].logic.as_mut().unwrap().values_mut().0[input] = true;
        physics.board_mut().fish = vec![(1, [5.0, -3.0, 5.0])];
        physics.tick_logic(&mut vehicles, 5);
        for (tick, on, mode, sources, bodies) in [(6, true, false, 1, false), (7, false, false, 0, false), (8, false, true, 0, false), (9, true, true, 0, true), (11, true, false, 2, false)] {
            let logic = vehicles[2].logic.as_mut().unwrap();
            logic.set_infinite_batteries(true);
            let places = logic.misc().list[0].places.clone();
            logic.values_mut().0[places[0] as usize] = on;
            logic.values_mut().0[places[1] as usize] = mode;
            physics.tick_logic(&mut vehicles, tick);
            let board = physics.board_mut();
            assert_eq!((board.sonar_sources.len(), board.sonar_bodies.iter().any(|l| !l.is_empty())), (sources, bodies), "tick {tick}");
            if mode {
                physics.tick_logic(&mut vehicles, tick + 1);
                assert!(physics.board_mut().sonar_bodies.iter().all(Vec::is_empty));
            }
        }
        // Nor without a sonar.
        vehicles.pop();
        physics.tick_logic(&mut vehicles, 12);
        assert!(gate(vehicles[0].logic.as_ref().unwrap(), 60).jamming && physics.board_mut().sonar_sources.is_empty());
    }

    /// Class 57's step-A ping and class-16 type-60's jam share manager+768,
    /// in component order. Both use their previous step-B latch; unlike the
    /// jammer, an invalid sonar tick leaves its latch on (`sub_140326670`).
    #[test]
    fn active_sonar_and_jammer_share_the_acoustic_ring_in_component_order() {
        let mut physics = Physics::new(None, []);
        let mut catalog = catalog();
        let sonar = "<c d=\"sonar\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"2\"/></o></c>";
        let jammer = "<c d=\"sonar_jammer\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"3\"/></o></c>";
        // The second vehicle's listens, else nothing is collected.
        let mut vehicles = vec![vehicle(&mut catalog, 1, [10.0, 20.0, 30.0], true, &(sonar.to_owned() + jammer)), vehicle(&mut catalog, 2, [0.0, 90.0, 0.0], true, sonar)];
        for v in &mut vehicles {
            assert!(physics.add(v));
        }
        let logic = vehicles[1].logic.as_mut().unwrap();
        let switch = logic.misc().list[0].places[0] as usize;
        logic.values_mut().0[switch] = true;
        let logic = vehicles[0].logic.as_mut().unwrap();
        logic.set_infinite_batteries(true);
        let inputs = logic.misc().list[0].places.clone();
        logic.values_mut().0[inputs[0] as usize] = true;
        logic.values_mut().0[inputs[1] as usize] = true;
        let jammer_input = gate(logic, 60).bools as usize;
        logic.values_mut().0[jammer_input] = true;

        physics.tick_logic(&mut vehicles, 1);
        assert!(physics.board_mut().sonar_sources.is_empty());
        physics.tick_logic(&mut vehicles, 2);
        let sources = &physics.board_mut().sonar_sources;
        assert_eq!(sources.iter().map(|s| s.strength.to_bits()).collect::<Vec<_>>(), [235.0f32.to_bits(), 170.0f32.to_bits()]);
        assert_eq!(sources[1].at[0] - sources[0].at[0], 0.25);

        let logic = vehicles[0].logic.as_mut().unwrap();
        logic.values_mut().0[inputs[0] as usize] = false;
        logic.values_mut().0[inputs[1] as usize] = false;
        logic.values_mut().0[jammer_input] = false;
        physics.tick_logic(&mut vehicles, 3);
        assert_eq!(physics.board_mut().sonar_sources.len(), 2);
        physics.tick_logic(&mut vehicles, 4);
        assert_eq!(physics.board_mut().sonar_sources.iter().map(|s| s.strength).collect::<Vec<_>>(), [235.0]);
        let logic = vehicles[0].logic.as_mut().unwrap();
        logic.values_mut().0[inputs[0] as usize] = true;
        physics.tick_logic(&mut vehicles, 5);
        assert_eq!(physics.board_mut().sonar_sources.len(), 1);
        physics.tick_logic(&mut vehicles, 6);
        assert!(physics.board_mut().sonar_sources.is_empty());
    }

    /// What a sonar 20 m down at the world's origin hears of a plate 30 m
    /// ahead: its ping's echo 24.7 to 37 m on, the third tick
    /// (`sub_140326670`), and, listening, an explosion there for the one
    /// tick after it (`sub_1404F2E50`). A plate between them hides nothing.
    #[test]
    fn a_sonars_ping_comes_back_from_a_hull_and_it_hears_an_explosion_once() {
        let mut physics = Physics::new(None, []);
        let mut catalog = catalog();
        let mut vehicles = vec![
            vehicle(&mut catalog, 1, [0.0, -20.0, 0.0], true, "<c d=\"sonar\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp z=\"2\"/></o></c>"),
            vehicle(&mut catalog, 2, [0.0, -20.0, 30.0], false, ""),
            vehicle(&mut catalog, 3, [0.0, -20.0, 15.0], true, ""),
        ];
        for v in &mut vehicles {
            assert!(physics.add(v));
        }
        let places = vehicles[0].logic.as_ref().unwrap().misc().list[0].places.clone();
        let contacts = |vehicles: &[Vehicle]| *vehicles[0].logic.as_ref().unwrap().composite(places[2]);
        for at in 0..2 {
            vehicles[0].logic.as_mut().unwrap().values_mut().0[places[at] as usize] = true;
        }
        let heard: Vec<u32> = (1..=5)
            .map(|tick| {
                physics.tick_logic(&mut vehicles, tick);
                let c = contacts(&vehicles);
                assert!(c.numbers[..2].iter().all(|n| n.abs() < 0.01), "ahead: {:?}", c.numbers);
                c.bools
            })
            .collect();
        assert_eq!(heard, [0, 0, 1, 0, 0]);
        vehicles[0].logic.as_mut().unwrap().values_mut().0[places[1] as usize] = false;
        physics.tick_logic(&mut vehicles, 6);
        assert_eq!(contacts(&vehicles).bools, 0, "nothing makes noise");
        physics.board_mut().blasts.push(sw_core::logic::sensor::SonarSource { at: [30.0, -20.0, 0.5], strength: 66.0 });
        physics.tick_logic(&mut vehicles, 7);
        let c = contacts(&vehicles);
        assert_eq!(c.bools, 1);
        assert!((c.numbers[0] - 0.25).abs() < 0.0011, "to +x: {:?}", c.numbers);
        physics.tick_logic(&mut vehicles, 8);
        assert_eq!(contacts(&vehicles).bools, 0);
    }

    /// The ground hides what is behind it from a sonar.
    #[test]
    fn the_ground_hides_a_noise_from_a_sonar() {
        let rom = floored("sonar-ground", -30.0);
        let mut physics = Physics::new(Some(rom.clone()), vec![(0, 0, "data/tiles/yard.xml".to_owned())]);
        let mut catalog = catalog();
        let mut vehicles = vec![vehicle(&mut catalog, 1, [0.0, -20.0, 0.0], true, "<c d=\"sonar\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp z=\"2\"/></o></c>")];
        assert!(physics.add(&mut vehicles[0]));
        let places = vehicles[0].logic.as_ref().unwrap().misc().list[0].places.clone();
        vehicles[0].logic.as_mut().unwrap().values_mut().0[places[0] as usize] = true;
        // The floor's tile is there after the first tick.
        physics.tick_logic(&mut vehicles, 1);
        physics.step(&mut vehicles, 1);
        for (tick, y, bools) in [(2, -25.0, 1), (3, -40.0, 0)] {
            physics.board_mut().blasts.push(sw_core::logic::sensor::SonarSource { at: [0.0, y, 5.0], strength: 66.0 });
            physics.tick_logic(&mut vehicles, tick);
            assert_eq!(vehicles[0].logic.as_ref().unwrap().composite(places[2]).bools, bools, "from {y}");
        }
        std::fs::remove_dir_all(&rom).unwrap();
    }

    /// A fixed plate with an altimeter and a distance sensor looking down
    /// on a floor, and a plate at rest with the same: both read their
    /// numbers after their first tick, as the original's do
    /// (`reference/notes/read_drive_logic.md` 3.8).
    #[test]
    fn sensors_have_their_numbers_from_the_first_tick() {
        let rom = floored("sensors-first", 10.0);
        let mut physics = Physics::new(Some(rom.clone()), vec![(0, 0, "data/tiles/yard.xml".to_owned())]);
        let mut catalog = catalog();
        let parts = "<c d=\"distance_sensor\"><o r=\"1,0,0,0,-1,0,0,0,-1\"><vp y=\"-1\"/></o></c><c d=\"altimeter\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp y=\"1\"/></o></c>";
        let mut vehicles = vec![vehicle(&mut catalog, 1, [-40.0, 20.0, 0.0], true, parts), vehicle(&mut catalog, 2, [40.0, 10.5, 0.0], false, parts)];
        for v in &mut vehicles {
            assert!(physics.add(v));
        }
        physics.tick_logic(&mut vehicles, 1);
        let reading = |v: &Vehicle, gate_type: u8| {
            let logic = v.logic.as_ref().unwrap();
            logic.number(gate(logic, gate_type).numbers + 3)
        };
        let fixed = (reading(&vehicles[0], 23), reading(&vehicles[0], 18));
        let resting = (reading(&vehicles[1], 23), reading(&vehicles[1], 18));
        eprintln!("physics: first tick: a fixed plate 20 m up reads {:.3} m down to the floor and {:.2} m high; one on the floor {:.3} m and {:.2} m", fixed.0, fixed.1, resting.0, resting.1);
        // The floor's tile is read in when a vehicle first comes near it,
        // after this tick: until then the ray goes on through the sea.
        assert!((fixed.0 > 19.7 || (fixed.0 - 9.625).abs() < 0.05) && (fixed.1 - 20.25).abs() < 0.2, "{fixed:?}");
        assert!(resting.1 > 10.0, "{resting:?}");
        std::fs::remove_dir_all(&rom).unwrap();
    }

    /// A plate of three by three blocks, fixed or not, with `more` on it.
    pub(super) fn vehicle(catalog: &mut Catalog, id: u32, pos: [f64; 3], fixed: bool, more: &str) -> Vehicle {
        let mut text = format!("<vehicle is_static=\"{fixed}\"><bodies><body unique_id=\"1\"><components>");
        for (x, z) in (-1..=1).flat_map(|x| (-1..=1).map(move |z| (x, z))) {
            text += &format!("<c><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" z=\"{z}\"/></o></c>");
        }
        text += more;
        text += "</components></body></bodies></vehicle>";
        let mut definition = Definition::parse(&text, Some(catalog)).unwrap();
        let mut logic = definition.logic.take();
        // The distance sensor and the radar work only with electricity
        // (`sub_1402D7680`, 0x1402D85A4, 0x1402D9A1F); these plates have
        // no battery.
        if let Some(logic) = &mut logic {
            logic.set_infinite_batteries(true);
        }
        Vehicle { transform: Transform { pos, ..Transform::default() }, definition, logic, ..crate::vehicle::tests::small(id) }
    }

    pub(super) fn gate(logic: &Logic, gate_type: u8) -> Gate {
        *logic.gates().iter().find(|g| g.gate_type == gate_type).expect("the sensor")
    }

    /// A distance sensor under a fixed plate, pointing down: over a floor
    /// at 10 m and over the open sea, whose surface it does not see. A radar on a fixed plate looks
    /// along +z: a plate ahead of it is seen, one beside it is not, and
    /// the one seen has a radar detector that goes on.
    #[test]
    fn sensors_read_the_ground_the_water_and_other_vehicles() {
        let rom = floored("sensors", 10.0);
        let mut physics = Physics::new(Some(rom.clone()), vec![(0, 0, "data/tiles/yard.xml".to_owned())]);
        let mut catalog = catalog();
        let down = "<c d=\"distance_sensor\"><o r=\"1,0,0,0,-1,0,0,0,-1\"><vp y=\"-1\"/></o></c>";
        let radar = "<c d=\"radar\"><o r=\"1,0,0,0,1,0,0,0,1\" radar_fov=\"0.1\"><vp y=\"1\"/></o></c>";
        let detector = "<c d=\"radar_detector\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp y=\"1\"/></o></c>";
        let mut vehicles = vec![
            vehicle(&mut catalog, 1, [-40.0, 20.0, 0.0], true, down),
            vehicle(&mut catalog, 2, [5000.0, 20.0, 0.0], true, down),
            vehicle(&mut catalog, 3, [0.0, 20.0, 0.0], true, radar),
            vehicle(&mut catalog, 4, [0.0, 10.5, 40.0], false, detector),
            vehicle(&mut catalog, 5, [40.0, 10.5, 0.0], false, ""),
            // Facing -z, behind the plate it should not see.
            vehicle(&mut catalog, 6, [0.0, 20.0, -20.0], true, &radar.replace("1,0,0,0,1,0,0,0,1", "-1,0,0,0,1,0,0,0,-1")),
        ];
        for v in &mut vehicles {
            assert!(physics.add(v));
        }
        let mut detected = 0;
        for tick in 1..=240 {
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            detected += usize::from(vehicles[3].logic.as_ref().is_some_and(|l| l.on_off(gate(l, 56).bools + 2)));
        }
        let reading = |v: &Vehicle, gate_type: u8, slot: u32| {
            let logic = v.logic.as_ref().unwrap();
            logic.number(gate(logic, gate_type).numbers + slot)
        };
        let (ground, water) = (reading(&vehicles[0], 23, 3), reading(&vehicles[1], 23, 3));
        let r = vehicles[2].logic.as_ref().unwrap();
        let found = r.on_off(gate(r, 50).bools + 2);
        let radar_out: Vec<f32> = (3..7).map(|slot| reading(&vehicles[2], 50, slot)).collect();
        let away = vehicles[5].logic.as_ref().unwrap();
        let (away_found, away_distance) = (away.on_off(gate(away, 50).bools + 2), reading(&vehicles[5], 50, 3));
        eprintln!("physics: distance sensor 20 m up, its ray from 19.625: over a floor at 10 reads {ground:.3} m, over the sea {water:.3} m");
        eprintln!(
            "physics: radar at (0, 20.25, 0) facing +z: found {found}, distance {:.2} m, strength {:.2}, elevation {:.4} turns; the plate ahead at {:?} was told {detected} time(s); the one beside at {:?}",
            radar_out[0],
            radar_out[1],
            radar_out[2],
            vehicles[3].transform.pos.map(|v| (v * 100.0).round() / 100.0),
            vehicles[4].transform.pos.map(|v| (v * 100.0).round() / 100.0)
        );
        eprintln!("physics: radar at (0, 20.25, -20) facing -z, both plates outside its cone: found {away_found}, distance {away_distance}");
        assert!((ground - 9.625).abs() < 0.05, "{ground}");
        assert!(!away_found && away_distance == 0.0);
        // The original's reads the sea's floor (83.83 m from 5.9 m up where
        // the lab measured it), never the surface.
        assert!(water > 19.7, "{water}");
        assert!(found && (radar_out[0] - 41.3).abs() < 1.0 && radar_out[1] > 15.0 && radar_out[2] < 0.0, "{radar_out:?}");
        assert!(detected > 0);
        std::fs::remove_dir_all(&rom).unwrap();
    }

    /// A sensor's ray meets its own vehicle (0x140105980 leaves nothing
    /// out): a block of its own five voxels above its face, one flush
    /// before it, and the lab's numbers for the two on the original, 1.252
    /// and 0.252 m. And it looks every tick, at rest or fixed too: a
    /// vehicle that comes to stand before a fixed one's sensor is read in
    /// the very next tick, and so is its going away.
    #[test]
    fn a_distance_sensor_sees_its_own_vehicle_and_looks_every_tick() {
        let mut catalog = catalog();
        let up = |x: i32| format!("<c d=\"distance_sensor\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" y=\"1\"/></o></c>");
        let block = |x: i32, y: i32| format!("<c><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" y=\"{y}\"/></o></c>");
        let mut physics = Physics::new(None, Vec::new());
        let mut vehicles = vec![
            vehicle(&mut catalog, 1, [0.0, 50.0, 0.0], true, &(up(0) + &block(0, 7))),
            vehicle(&mut catalog, 2, [20.0, 50.0, 0.0], true, &(up(0) + &block(0, 3))),
            vehicle(&mut catalog, 3, [40.0, 50.0, 0.0], true, &up(0)),
            vehicle(&mut catalog, 4, [80.0, 60.0, 0.0], true, ""),
        ];
        for v in &mut vehicles {
            assert!(physics.add(v));
        }
        let reading = |v: &Vehicle| {
            let logic = v.logic.as_ref().unwrap();
            logic.number(gate(logic, 23).numbers + 3)
        };
        physics.tick_logic(&mut vehicles, 1);
        let (own, flush, free) = (reading(&vehicles[0]), reading(&vehicles[1]), reading(&vehicles[2]));
        eprintln!("physics: a distance sensor below a block of its own vehicle reads {own:.4} m, one flush before it {flush:.4} m, one under the sky {free}");
        assert!((own - 1.252).abs() < 0.0005 && (flush - 0.252).abs() < 0.0005, "{own} {flush}");
        assert_eq!(free, 500.0);
        // The plate goes over the third's sensor between two ticks.
        for tick in 2..5 {
            physics.tick_logic(&mut vehicles, tick);
        }
        vehicles[3].transform.pos = [40.0, 60.0, 0.0];
        physics.remove(4);
        assert!(physics.add(&mut vehicles[3]));
        physics.tick_logic(&mut vehicles, 5);
        let under = reading(&vehicles[2]);
        assert!((under - 9.502).abs() < 0.01, "{under}");
        physics.remove(4);
        physics.tick_logic(&mut vehicles, 6);
        assert_eq!(reading(&vehicles[2]), 500.0);
        // Nor does a person over it stop the ray, whose filter passes the
        // ghosts and the characters (measured with a player).
        if physics.is_bullet() {
            physics.stand(9, [40.0, 51.5, 0.0]);
            physics.tick_logic(&mut vehicles, 7);
            assert_eq!(reading(&vehicles[2]), 500.0);
        }
    }

    use sw_core::chip::Composite;
    use sw_core::logic::signal::{Attributes, Signal};
    use sw_core::world_fire::Chaff;

    /// The radios and the advanced radar of these tests, with their nodes
    /// in the game's order.
    pub(super) fn signal_catalog() -> Catalog {
        let mut catalog = catalog();
        let cell = || vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
        let node = |is_output, kind| LogicNode { is_output, kind, position: [0; 3] };
        // rx_*_v2: audio out, audio in, data out, data in, electric,
        // frequency, signal strength, transmit mode.
        let nodes = vec![node(true, 7), node(false, 7), node(true, 5), node(false, 5), node(false, 4), node(false, 1), node(true, 1), node(false, 0)];
        let radio = ComponentDefinition {
            class: 45,
            flags: 0x1000_0000,
            mass: 5.0,
            voxels: cell(),
            node_orientations: vec![0; nodes.len()],
            nodes,
            signal: Attributes { rx_range: 100.0, ..Attributes::default() },
            ..Default::default()
        };
        catalog.insert("radio", radio);
        // radar_advanced: electric, activate, data, rotation, gimbal.
        let nodes = vec![node(false, 4), node(false, 0), node(true, 5), node(true, 1), node(false, 5)];
        let radar = ComponentDefinition {
            class: 56,
            mass: 5.0,
            voxels: cell(),
            node_orientations: vec![0; nodes.len()],
            nodes,
            radar_range: 60000.0,
            signal: Attributes { radar_speed: 0.04, ..Attributes::default() },
            ..Default::default()
        };
        catalog.insert("radar_advanced", radar);
        catalog
    }

    pub(super) fn radio_of(v: &crate::vehicle::Vehicle) -> sw_core::logic::signal::Radio {
        v.logic.as_ref().unwrap().signals().iter().find_map(|s| if let Signal::Radio(r) = s { Some(*r) } else { None }).expect("a radio")
    }

    /// A transmitter on one plate and receivers on three others: one on
    /// the same frequency 60 m away gets the data and a strength of
    /// 1 - 60 / 200, one on another frequency and one beyond the two
    /// ranges get nothing; the same receiver hears nothing once the
    /// transmitter stops.
    #[test]
    fn a_radio_carries_data_to_another_vehicle_on_its_frequency_within_range() {
        let mut catalog = signal_catalog();
        let radio = "<c d=\"radio\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp y=\"1\"/></o></c>";
        let mut vehicles: Vec<Vehicle> = [(1, 0.0), (2, 60.0), (3, 30.0), (4, 500.0)].iter().map(|&(id, x)| vehicle(&mut catalog, id, [x, 20.0, 0.0], true, radio)).collect();
        // Radios work by their power (`sub_140346850`): these have no
        // wires, so the game's infinite batteries power them.
        for v in &mut vehicles {
            v.logic.as_mut().unwrap().set_infinite_batteries(true);
        }
        let mut physics = Physics::new(None, Vec::new());
        for v in &mut vehicles {
            assert!(physics.add(v));
        }
        let set = |v: &mut Vehicle, frequency: f32, transmit: bool, data: Option<Composite>| {
            let r = radio_of(v);
            let (bools, numbers, composites) = v.logic.as_mut().unwrap().values_mut();
            numbers[r.numbers[0] as usize] = frequency;
            bools[r.transmit as usize] = transmit;
            if let Some(data) = data {
                composites[r.data_in as usize] = data;
            }
        };
        let mut data = Composite::default();
        data.bools = 0b101;
        data.numbers[0] = 42.5;
        data.numbers[31] = -3.0;
        set(&mut vehicles[0], 5.4, true, Some(data));
        set(&mut vehicles[1], 5.0, false, None);
        set(&mut vehicles[2], 6.0, false, None);
        set(&mut vehicles[3], 5.0, false, None);
        for tick in 1..=4 {
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
        }
        let got = |v: &Vehicle| {
            let r = radio_of(v);
            let logic = v.logic.as_ref().unwrap();
            (*logic.composite(r.data_out), logic.number(r.signal))
        };
        let (near, near_strength) = got(&vehicles[1]);
        let (other, other_strength) = got(&vehicles[2]);
        let (far, far_strength) = got(&vehicles[3]);
        eprintln!(
            "physics: radio on 5 at x=0 sends {:?}: at 60 m on 5 the receiver got bools {:#b}, channel 1 {}, channel 32 {}, strength {near_strength:.4}; at 30 m on 6 strength {other_strength}; at 500 m on 5 strength {far_strength}; board {:?}",
            (data.bools, data.numbers[0]),
            near.bools,
            near.numbers[0],
            near.numbers[31],
            physics.board_mut().radio_counts()
        );
        assert_eq!(near, data);
        assert!((near_strength - 0.7).abs() < 0.01, "{near_strength}");
        assert_eq!((other, other_strength), (Composite::default(), 0.0));
        assert_eq!((far, far_strength), (Composite::default(), 0.0));
        // The transmitter goes over to receiving: nothing is on the air.
        set(&mut vehicles[0], 5.0, false, None);
        for tick in 5..=7 {
            physics.tick_logic(&mut vehicles, tick);
        }
        assert_eq!(got(&vehicles[1]), (Composite::default(), 0.0));
    }

    /// An advanced radar on a fixed plate, looking along +z without
    /// sweeping, and a plate that lies 40 m ahead of it on a floor: the
    /// radar's data composite has it as its first target.
    #[test]
    fn an_advanced_radar_reports_a_second_vehicle() {
        let rom = floored("radar56", 10.0);
        let mut physics = Physics::new(Some(rom.clone()), vec![(0, 0, "data/tiles/yard.xml".to_owned())]);
        let mut catalog = signal_catalog();
        let radar = "<c d=\"radar_advanced\"><o r=\"1,0,0,0,1,0,0,0,1\" m_fov_x=\"0.25\" m_fov_y=\"0.25\" m_sweep_mode=\"0\"><vp y=\"1\"/></o></c>";
        let mut vehicles = vec![vehicle(&mut catalog, 1, [0.0, 20.0, 0.0], true, radar), vehicle(&mut catalog, 2, [0.0, 10.5, 40.0], false, "")];
        // Unwired: the radar works with infinite batteries (`sub_1402CCBE0`).
        vehicles[0].logic.as_mut().unwrap().set_infinite_batteries(true);
        for v in &mut vehicles {
            assert!(physics.add(v));
        }
        let r = vehicles[0].logic.as_ref().unwrap().signals().iter().find_map(|s| if let Signal::Radar(r) = s { Some(*r) } else { None }).expect("a radar");
        vehicles[0].logic.as_mut().unwrap().values_mut().0[r.active as usize] = true;
        let mut seen = 0;
        for tick in 1..=120 {
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            seen += usize::from(vehicles[0].logic.as_ref().unwrap().composite(r.data).bools & 1 != 0);
        }
        let c = *vehicles[0].logic.as_ref().unwrap().composite(r.data);
        eprintln!(
            "physics: advanced radar at (0, 20.25, 0) looking +z, a plate at {:?}: target 1 found {} of 120 ticks; distance {:.2} m, azimuth {:.4}, elevation {:.4} turns, seen {} ticks ago; reach {:.0} m, a scan every {} tick(s)",
            vehicles[1].transform.pos.map(|v| (v * 100.0).round() / 100.0),
            seen,
            c.numbers[0],
            c.numbers[1],
            c.numbers[2],
            c.numbers[3],
            r.reach,
            r.interval
        );
        assert!(c.bools & 1 != 0 && c.bools & 2 == 0, "{c:?}");
        assert!((c.numbers[0] - 41.3).abs() < 1.5 && c.numbers[1].abs() < 0.01 && c.numbers[2] < -0.02, "{:?}", &c.numbers[..4]);
        std::fs::remove_dir_all(&rom).unwrap();
    }

    /// The ghost sphere a wheel keeps round its ball carries its vehicle's
    /// owner record: between an advanced radar and a plate 40 m ahead, the
    /// radar's own or the plate's hides nothing, another vehicle's does.
    #[test]
    fn a_wheels_ghost_hides_only_what_is_behind_another_vehicle() {
        if !sw_core::space::backend::BULLET_BUILT {
            return; // Only Bullet has ghosts.
        }
        let rom = floored("radar-ghost", 10.0);
        let mut catalog = signal_catalog();
        let radar = "<c d=\"radar_advanced\"><o r=\"1,0,0,0,1,0,0,0,1\" m_fov_x=\"0.25\" m_fov_y=\"0.25\" m_sweep_mode=\"0\"><vp y=\"1\"/></o></c>";
        let mut seen = Vec::new();
        for owner in [None, Some(1), Some(2), Some(3)] {
            let new = || Physics::new(Some(rom.clone()), vec![(0, 0, "data/tiles/yard.xml".to_owned())]);
            let mut physics = sw_core::space::with_backend(sw_core::space::Backend::Bullet, new);
            let mut vehicles = vec![
                vehicle(&mut catalog, 1, [0.0, 20.0, 0.0], true, radar),
                vehicle(&mut catalog, 2, [0.0, 10.5, 40.0], false, ""),
                vehicle(&mut catalog, 3, [40.0, 20.0, 0.0], true, ""),
            ];
            vehicles[0].logic.as_mut().unwrap().set_infinite_batteries(true);
            for v in &mut vehicles {
                assert!(physics.add(v));
            }
            let r = vehicles[0].logic.as_ref().unwrap().signals().iter().find_map(|s| if let Signal::Radar(r) = s { Some(*r) } else { None }).expect("a radar");
            vehicles[0].logic.as_mut().unwrap().values_mut().0[r.active as usize] = true;
            for tick in 1..=60 {
                physics.tick_logic(&mut vehicles, tick);
                physics.step(&mut vehicles, tick);
            }
            // Half way to the plate, where only the ghost can be in the way.
            let at = vehicles[1].transform.pos;
            let middle = [at[0] / 2.0, (20.25 + at[1]) / 2.0, at[2] / 2.0];
            if let Some(owner) = owner {
                assert!(physics.put_ghost(owner, middle, 1.0));
            }
            let mut found = 0;
            for tick in 61..=120 {
                physics.tick_logic(&mut vehicles, tick);
                physics.step(&mut vehicles, tick);
                found += usize::from(vehicles[0].logic.as_ref().unwrap().composite(r.data).bools & 1 != 0);
            }
            seen.push(found > 0);
        }
        assert_eq!(seen, [true, true, true, false], "no ghost, the radar's own, the target's, another vehicle's");
        std::fs::remove_dir_all(&rom).unwrap();
    }

    /// A cloud of chaff 25 m ahead of an advanced radar, between it and a
    /// plate 40 m ahead: the radar takes the cloud first (it scores 1e7
    /// against the plate's mass) and the plate second, and only the plate
    /// is reported - an event 148 for its vehicle every scan, none for the
    /// cloud. A type-50 radar behind it is not taken in by the cloud: it
    /// reports the plate.
    #[test]
    fn an_advanced_radar_takes_a_cloud_of_chaff_first() {
        let rom = floored("radar56-chaff", 10.0);
        let mut physics = Physics::new(Some(rom.clone()), vec![(0, 0, "data/tiles/yard.xml".to_owned())]);
        let mut catalog = signal_catalog();
        let radar = "<c d=\"radar_advanced\"><o r=\"1,0,0,0,1,0,0,0,1\" m_fov_x=\"0.25\" m_fov_y=\"0.25\" m_sweep_mode=\"0\"><vp y=\"1\"/></o></c>";
        let plain = "<c d=\"radar\"><o r=\"1,0,0,0,1,0,0,0,1\" radar_fov=\"0.1\"><vp y=\"1\"/></o></c>";
        let mut vehicles = vec![
            vehicle(&mut catalog, 1, [0.0, 20.0, 0.0], true, radar),
            vehicle(&mut catalog, 2, [0.0, 10.5, 40.0], false, ""),
            // Behind the first, looking past it (below its plate).
            vehicle(&mut catalog, 3, [0.0, 20.0, -10.0], true, plain),
        ];
        vehicles[0].logic.as_mut().unwrap().set_infinite_batteries(true);
        for v in &mut vehicles {
            assert!(physics.add(v));
        }
        let r = vehicles[0].logic.as_ref().unwrap().signals().iter().find_map(|s| if let Signal::Radar(r) = s { Some(*r) } else { None }).expect("a radar");
        vehicles[0].logic.as_mut().unwrap().values_mut().0[r.active as usize] = true;
        let cloud = Chaff { position: [0.0, 20.25, 25.0], left: 360.0 };
        let (mut reports, mut plain_found) = (Vec::new(), 0);
        for tick in 1..=120 {
            physics.board_mut().chaff = vec![cloud];
            physics.tick_logic(&mut vehicles, tick);
            reports.extend(physics.board_mut().take_reports());
            physics.step(&mut vehicles, tick);
            let p = vehicles[2].logic.as_ref().unwrap();
            plain_found += usize::from(p.on_off(gate(p, 50).bools + 2));
        }
        let c = *vehicles[0].logic.as_ref().unwrap().composite(r.data);
        eprintln!(
            "physics: advanced radar, a cloud 25 m and a plate 40 m ahead: targets {:#b}, first {:.2} m, second {:.2} m; {} reports ({:?}); the type-50 radar found the plate {plain_found} of 120 ticks",
            c.bools,
            c.numbers[0],
            c.numbers[4],
            reports.len(),
            {
                let mut v = reports.clone();
                v.dedup();
                v
            }
        );
        assert!(c.bools & 0b11 == 0b11, "{c:?}");
        assert!((c.numbers[0] - 25.0).abs() < 0.5, "{:?}", &c.numbers[..8]);
        assert!((c.numbers[4] - 41.3).abs() < 1.5, "{:?}", &c.numbers[..8]);
        assert!(reports.iter().all(|&v| v == 2) && reports.len() >= 110, "{reports:?}");
        assert!(plain_found >= 110, "{plain_found}");
        std::fs::remove_dir_all(&rom).unwrap();
    }

    /// A vehicle that is not loaded (the manager's list `+744`) is told by
    /// an advanced radar up to the far end of its view, whose corners are
    /// beyond its reach, when it is large enough for the distance, higher
    /// than 4 m below the sea and not hidden; nobody's radar detector
    /// hears of it.
    #[test]
    fn an_advanced_radar_sees_vehicles_that_are_not_loaded() {
        let rom = floored("radar56-far", 10.0);
        let mut physics = Physics::new(Some(rom.clone()), vec![(0, 0, "data/tiles/yard.xml".to_owned())]);
        let mut catalog = signal_catalog();
        let radar = "<c d=\"radar_advanced\"><o r=\"1,0,0,0,1,0,0,0,1\" m_fov_x=\"0.25\" m_fov_y=\"0.25\" m_sweep_mode=\"0\"><vp y=\"1\"/></o></c>";
        let mut vehicles = vec![vehicle(&mut catalog, 1, [0.0, 20.0, 0.0], true, radar)];
        vehicles[0].logic.as_mut().unwrap().set_infinite_batteries(true);
        assert!(physics.add(&mut vehicles[0]));
        let r = vehicles[0].logic.as_ref().unwrap().signals().iter().find_map(|s| if let Signal::Radar(r) = s { Some(*r) } else { None }).expect("a radar");
        vehicles[0].logic.as_mut().unwrap().values_mut().0[r.active as usize] = true;
        let ahead = f64::from(r.reach) * 0.9;
        let distance = ahead.hypot(ahead * 0.8);
        assert!(distance > f64::from(r.reach));
        let far = |at, size| sw_core::logic::sensor::Unloaded { at, size };
        physics.board_mut().unloaded = vec![
            far([ahead * 0.8, 20.25, ahead], 1e7),
            // Behind it, past its view's end, too small, deep in the sea.
            far([0.0, 20.25, -ahead], 1e7),
            far([0.0, 20.25, f64::from(r.reach) * 1.01], 1e7),
            far([0.0, 20.25, ahead], 1.0),
            far([0.0, -4.5, ahead], 1e8),
        ];
        let mut reports = Vec::new();
        for tick in 1..=120 {
            physics.tick_logic(&mut vehicles, tick);
            reports.extend(physics.board_mut().take_reports());
            physics.step(&mut vehicles, tick);
        }
        let c = *vehicles[0].logic.as_ref().unwrap().composite(r.data);
        assert_eq!(c.bools, 1, "{:?}", &c.numbers[..8]);
        assert!((c.numbers[0] / distance as f32 - 1.0).abs() < 0.0101, "{:?}", &c.numbers[..8]);
        assert!(reports.is_empty(), "{reports:?}");
        std::fs::remove_dir_all(&rom).unwrap();
    }

    /// The advanced radar's view is bounded sideways by `m_fov_y` and up
    /// and down by `m_fov_x` (`sub_1402CCBE0`'s planes): a plate 30 deg to
    /// the side at the radar's height is seen by a radar of fov x 0.02,
    /// y 0.25 (45 deg to each side, 3.6 up and down) and not by one of x
    /// 0.25, y 0.02. And it is seen every scan while the radar stands.
    #[test]
    fn an_advanced_radar_looks_sideways_by_its_fov_y() {
        let mut found = Vec::new();
        for (fx, fy) in [(0.02, 0.25), (0.25, 0.02)] {
            let rom = floored(&format!("radar56-fov-{fx}"), 10.0);
            let mut physics = Physics::new(Some(rom.clone()), vec![(0, 0, "data/tiles/yard.xml".to_owned())]);
            let mut catalog = signal_catalog();
            let radar = format!("<c d=\"radar_advanced\"><o r=\"1,0,0,0,1,0,0,0,1\" m_fov_x=\"{fx}\" m_fov_y=\"{fy}\" m_sweep_mode=\"0\"><vp y=\"1\"/></o></c>");
            let mut vehicles = vec![vehicle(&mut catalog, 1, [0.0, 10.25, 0.0], true, &radar), vehicle(&mut catalog, 2, [23.0, 10.5, 40.0], false, "")];
            vehicles[0].logic.as_mut().unwrap().set_infinite_batteries(true);
            for v in &mut vehicles {
                assert!(physics.add(v));
            }
            let r = vehicles[0].logic.as_ref().unwrap().signals().iter().find_map(|s| if let Signal::Radar(r) = s { Some(*r) } else { None }).expect("a radar");
            vehicles[0].logic.as_mut().unwrap().values_mut().0[r.active as usize] = true;
            let mut seen = 0;
            for tick in 1..=120 {
                physics.tick_logic(&mut vehicles, tick);
                physics.step(&mut vehicles, tick);
                seen += usize::from(vehicles[0].logic.as_ref().unwrap().composite(r.data).bools & 1 != 0);
            }
            let c = *vehicles[0].logic.as_ref().unwrap().composite(r.data);
            eprintln!(
                "physics: advanced radar fov x {fx} y {fy}, a plate 30 deg to its side at {:?}: found in {seen} of 120 ticks; distance {:.2} m, azimuth {:.4} turns; reach {:.0} m, a scan every {} tick(s)",
                vehicles[1].transform.pos.map(|v| (v * 100.0).round() / 100.0),
                c.numbers[0],
                c.numbers[1],
                r.reach,
                r.interval
            );
            found.push((seen, c));
            std::fs::remove_dir_all(&rom).unwrap();
        }
        let (wide, c) = found[0];
        assert!(wide >= 110 && (c.numbers[0] - 46.1).abs() < 2.0 && (c.numbers[1].abs() - 0.083).abs() < 0.01, "{:?}", found[0]);
        assert_eq!(found[1].0, 0, "{:?}", found[1]);
    }

    /// A wind sensor and a rain sensor on a fixed plate read the
    /// session's weather: the menu's wind at full toward +x is 40 m/s at
    /// sea level, a little less 20 m up; the rain the slider's.
    #[test]
    fn the_wind_and_rain_sensors_read_the_weather() {
        let rom = floored("sensors-weather", 10.0);
        let mut physics = Physics::new(Some(rom.clone()), vec![(0, 0, "data/tiles/yard.xml".to_owned())]);
        let mut catalog = catalog();
        let parts = "<c d=\"wind_sensor\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp y=\"1\"/></o></c><c d=\"rain_sensor\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"1\" y=\"1\"/></o></c>";
        let mut vehicles = vec![vehicle(&mut catalog, 1, [0.0, 20.0, 0.0], true, parts)];
        assert!(physics.add(&mut vehicles[0]));
        let mut sky = crate::weather::Sky::default();
        sky.request(44, &[0]);
        sky.request(74, &[0]);
        sky.request(73, &(-std::f32::consts::FRAC_PI_2).to_le_bytes());
        sky.request(42, &[0.5f32.to_le_bytes(), 0.0f32.to_le_bytes(), 1.0f32.to_le_bytes()].concat());
        // The sliders' values close in at 1 % a tick; set them home.
        sky.weather.rain = 0.5;
        sky.weather.wind = 1.0;
        for tick in 1..=120 {
            physics.board_mut().weather.clone_from(&sky.weather);
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
        }
        let reading = |gate_type: u8, slot: u32| {
            let logic = vehicles[0].logic.as_ref().unwrap();
            logic.number(gate(logic, gate_type).numbers + slot)
        };
        let (speed, direction, rain) = (reading(41, 3), reading(41, 4), reading(40, 3));
        let want = sky.weather.wind_at([0.0, 20.25, 0.0])[0];
        eprintln!("physics: weather: wind sensor 20 m up in a full gale toward +x reads {speed:.2} m/s, direction {direction:.3} turns (the field says {want:.2}); rain sensor {rain:.2}");
        assert!((want - 40.0 * sw_core::flight::air::air(20.25)).abs() < 1e-3);
        assert!((speed - want).abs() < 0.2, "{speed} {want}");
        // Faded by the height: 0.5 * (1 - 20/10000).
        assert!((rain - 0.499).abs() < 1e-3, "{rain}");
        std::fs::remove_dir_all(&rom).unwrap();
    }
}
