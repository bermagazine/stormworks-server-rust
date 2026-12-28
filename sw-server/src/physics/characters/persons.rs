//! The characters as the vehicles' player sensors count them: where each
//! is, and which closed air volume of which vehicle its head is in (v1.15.33
//! 0x14043AC90, the key `+1568..+1576`; the count is 0x140630780's); and as
//! the radars see them.

use sw_core::logic::sensor::{Person, Target};
use sw_core::space::characters::{CAPSULE_MASS, CROUCHED_HEIGHT, FOOT_MASS, FOOT_RADIUS, RADIUS, SEATED_MASS, SEATED_OTHER_MASS, STANDING_HEIGHT};

use super::{Physics, Vehicle};

/// What the bodies of a character its client moves weigh (v1.15.33
/// 0x140441480): as made 12.5, 12.5 and 25 kg, but ten ticks after its
/// making and after each jump (0x140445A90, `+9280` and `+9284`) 2.5 kg the
/// standing capsule and next to nothing the crouched one and the foot,
/// until it gets up from a seat. Measured: a class-16 radar 3 m from a
/// player reads a strength of 0.8333.
#[derive(Debug, Clone, Copy)]
pub(super) struct Weight {
    /// `+9280`: the ticks since.
    count: u32,
    full: bool,
}

impl Default for Weight {
    fn default() -> Weight {
        Weight { count: 0, full: true }
    }
}

impl Weight {
    /// Its tick; `jumps` when it leaves the ground now (0x140447370; that a
    /// clip can hold the jump back is not looked at).
    pub(super) fn tick(&mut self, jumps: bool) {
        self.count = self.count.saturating_add(1);
        if matches!(self.count, 10 | 21) {
            self.full = false;
        }
        if jumps && self.count > 30 {
            self.count = 0;
        }
    }

    /// Up from its seat (0x14049E010).
    pub(super) fn got_up(&mut self) {
        self.full = true;
    }

    /// The standing capsule's, the crouched one's and the foot's.
    fn masses(self) -> [f32; 3] {
        if self.full {
            [CAPSULE_MASS, CAPSULE_MASS, FOOT_MASS]
        } else {
            [SEATED_MASS, SEATED_OTHER_MASS, SEATED_OTHER_MASS]
        }
    }
}

impl Physics {
    /// Every character with a body onto the board. Only called while a
    /// vehicle has a player sensor.
    pub(in crate::physics) fn collect_persons(&mut self, vehicles: &[Vehicle]) {
        let mut persons = std::mem::take(&mut self.board.persons);
        persons.clear();
        let rooms = if self.characters.list.is_empty() { Default::default() } else { self.rooms(vehicles) };
        for i in 0..self.characters.list.len() {
            let room = rooms.place(vehicles, self.head_of(i)).map(|p| (p.vehicle, p.index as u32));
            let e = &self.characters.list[i];
            persons.push(Person { kind: u8::from(e.npc.is_some()), at: e.position, room });
        }
        self.board.persons = persons;
    }

    /// The people a radar can see (0x1407778A0, 0x140777CF0: owners of kind
    /// 2 that do not sit), after the vehicles' bodies: each of their three
    /// bodies by what it weighs ([`Weight`], an NPC's as they were last set). Measured, radars of both kinds 3 m from a player report
    /// the standing capsule alone, at 3.0000 m.
    pub(in crate::physics) fn collect_people_targets(&mut self) {
        self.board.person_bodies.clear();
        for e in &self.characters.list {
            let bodies = [e.bodies.standing, e.bodies.crouched, e.bodies.foot];
            self.board.person_bodies.extend(bodies.map(|body| (body, e.id)));
            if e.seated {
                continue;
            }
            let halves = [STANDING_HEIGHT * 0.5 + RADIUS, CROUCHED_HEIGHT * 0.5 + RADIUS, FOOT_RADIUS];
            let masses = e.npc.as_ref().map_or(e.weight.masses(), |npc| npc.masses);
            for ((body, mass), half) in bodies.into_iter().zip(masses).zip(halves) {
                // Too light for any radar at any distance that matters.
                if mass <= SEATED_OTHER_MASS {
                    continue;
                }
                // The server moves an NPC's bodies, which only Bullet has
                // where they are.
                let at = if e.npc.is_some() { self.space.npc_body(body).map(|b| b.position) } else { self.space.frame(body).map(|f| f.centre) };
                let Some(centre) = at else { continue };
                let (under, over) = Target::reaching(centre[1] - f64::from(half), centre[1] + f64::from(half));
                self.board.targets.push(Target { vehicle: 0, key: body.key(), centre, mass, under, over });
            }
        }
    }

    /// For tests: one person, standing with the middle of its capsule's
    /// foot at a place.
    #[cfg(test)]
    pub(crate) fn stand(&mut self, id: u32, position: [f64; 3]) {
        self.put_person(id, position, false);
    }

    #[cfg(test)]
    pub(crate) fn put_person(&mut self, id: u32, position: [f64; 3], seated: bool) {
        self.keep_characters(&[]);
        self.seat_person(id, position, seated);
        for _ in 0..10 {
            self.move_characters(&[]);
        }
    }

    /// For tests: one NPC alone, past its first ticks.
    #[cfg(test)]
    pub(crate) fn stand_npc(&mut self, id: u32, position: [f64; 3]) {
        self.keep_characters(&[]);
        self.keep_characters(&[super::Live { id, position, male: true, look: [0.0; 2], seated: false, dead: false, keys: super::Keys::default(), outfit: 0, npc: true }]);
        self.teleport_npc(id, position);
        for _ in 0..30 {
            self.move_characters(&[]);
        }
    }

    /// The person of [`Physics::put_person`] sits down or gets up.
    #[cfg(test)]
    pub(crate) fn seat_person(&mut self, id: u32, position: [f64; 3], seated: bool) {
        self.keep_characters(&[super::Live { id, position, male: true, look: [0.0; 2], seated, dead: false, keys: super::Keys::default(), outfit: 0, npc: false }]);
    }

    #[cfg(test)]
    pub(crate) fn is_bullet(&self) -> bool {
        self.space.is_bullet()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_character_is_light_ten_ticks_after_it_is_made_and_after_a_jump() {
        let full = [CAPSULE_MASS, CAPSULE_MASS, FOOT_MASS];
        let light = [SEATED_MASS, SEATED_OTHER_MASS, SEATED_OTHER_MASS];
        let mut weight = Weight::default();
        let mut run = |weight: &mut Weight, ticks: u32| (0..ticks).for_each(|_| weight.tick(false));
        run(&mut weight, 9);
        assert_eq!(weight.masses(), full);
        run(&mut weight, 1);
        assert_eq!(weight.masses(), light);
        run(&mut weight, 90);
        // Up from a seat, for as long as it does not jump.
        weight.got_up();
        run(&mut weight, 500);
        assert_eq!(weight.masses(), full);
        weight.tick(true);
        run(&mut weight, 9);
        assert_eq!(weight.masses(), full);
        run(&mut weight, 1);
        assert_eq!(weight.masses(), light);
        // It is looked at again 21 ticks after, and a jump before 30 is none.
        weight.got_up();
        run(&mut weight, 11);
        assert_eq!(weight.masses(), light);
        weight.got_up();
        weight.tick(true);
        run(&mut weight, 10);
        assert_eq!(weight.masses(), full, "the first one's count went on");
    }
}
