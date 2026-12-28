//! The characters as the vehicles' player sensors count them: where each
//! is, and which closed air volume of which vehicle its head is in (v1.15.33
//! 0x14043AC90, the key `+1568..+1576`; the count is 0x140630780's); and as
//! the radars see them.

use sw_core::logic::sensor::{Person, Target};
use sw_core::space::characters::{CAPSULE_MASS, CROUCHED_HEIGHT, FOOT_MASS, FOOT_RADIUS, RADIUS, SEATED_MASS, SEATED_OTHER_MASS, STANDING_HEIGHT};

use super::{matrix3, Physics, Vehicle};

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
        let hulls = if self.characters.list.is_empty() { Vec::new() } else { self.hulls(vehicles) };
        for i in 0..self.characters.list.len() {
            let room = if hulls.is_empty() { None } else { room_in(&hulls, self.upper_point(i)) };
            let e = &self.characters.list[i];
            persons.push(Person { kind: 0, at: e.position, room });
        }
        self.board.persons = persons;
    }

    /// The people a radar can see (0x1407778A0, 0x140777CF0: owners of kind
    /// 2 that do not sit), after the vehicles' bodies: each of their three
    /// bodies by what it weighs ([`Weight`]). Measured, radars of both kinds
    /// 3 m from a player report the standing capsule alone, at 3.0000 m.
    pub(in crate::physics) fn collect_people_targets(&mut self) {
        self.board.person_bodies.clear();
        for e in &self.characters.list {
            let bodies = [e.bodies.standing, e.bodies.crouched, e.bodies.foot];
            self.board.person_bodies.extend(bodies.map(|body| (body, e.id)));
            if e.seated {
                continue;
            }
            let halves = [STANDING_HEIGHT * 0.5 + RADIUS, CROUCHED_HEIGHT * 0.5 + RADIUS, FOOT_RADIUS];
            for ((body, mass), half) in bodies.into_iter().zip(e.weight.masses()).zip(halves) {
                // Too light for any radar at any distance that matters.
                if mass <= SEATED_OTHER_MASS {
                    continue;
                }
                let Some(f) = self.space.frame(body) else { continue };
                let (low, high) = (f.centre[1] - f64::from(half), f.centre[1] + f64::from(half));
                self.board.targets.push(Target { vehicle: 0, key: body.key(), centre: f.centre, mass, low, high });
            }
        }
    }

    /// The point of a character its room is told by (0x1404452C0): over
    /// the standing capsule's centre by `(1.2 r + h) / 2` along its up,
    /// and moved by the seat's `seat_camera` when it sits. A crouching
    /// character's is lower (`+9308`), which is not known here.
    fn upper_point(&self, i: usize) -> [f64; 3] {
        let e = &self.characters.list[i];
        let mut p = [0.0f32, (RADIUS * 1.2 + STANDING_HEIGHT) * 0.5, 0.0];
        if let Some(seat) = e.seat.filter(|_| e.seated) {
            p = [0, 1, 2].map(|k| p[k] + seat.camera[k]);
        }
        let p = p.map(f64::from);
        let m = self.capsule_matrix(i);
        [0, 1, 2].map(|k| p[0] * m[k] + p[1] * m[4 + k] + p[2] * m[8 + k] + m[12 + k])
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

    /// The person of [`Physics::put_person`] sits down or gets up.
    #[cfg(test)]
    pub(crate) fn seat_person(&mut self, id: u32, position: [f64; 3], seated: bool) {
        self.keep_characters(&[super::Live { id, position, male: true, look: [0.0; 2], seated, dead: false, keys: super::Keys::default() }]);
    }

    #[cfg(test)]
    pub(crate) fn is_bullet(&self) -> bool {
        self.space.is_bullet()
    }

    /// Every vehicle's body with closed air volumes, and where it is.
    pub(in crate::physics) fn hulls<'a>(&self, vehicles: &'a [Vehicle]) -> Vec<Hull<'a>> {
        let mut hulls: Vec<Hull<'a>> = Vec::new();
        for (i, vehicle) in vehicles.iter().enumerate() {
            let Some(logic) = vehicle.logic.as_ref() else { continue };
            for compartment in &logic.drive().fluids.compartments {
                let body = compartment.body;
                if hulls.last().is_some_and(|h| (h.vehicle, h.body) == (vehicle.id, body)) {
                    continue;
                }
                let (Some((centre, turn)), Some(from)) = (self.body_frame(&vehicles[i..=i], vehicle.id, body), vehicle.definition.centres.get(body as usize)) else { continue };
                hulls.push(Hull { vehicle: vehicle.id, body, logic, centre, turn: matrix3(turn), from: *from });
            }
        }
        hulls
    }
}

/// A body with closed air volumes: the place and the rotation of its
/// centre of mass, and where that is from the origin of its grid.
pub(in crate::physics) struct Hull<'a> {
    vehicle: u32,
    body: u32,
    logic: &'a sw_core::logic::Logic,
    centre: [f64; 3],
    turn: [f64; 9],
    from: [f32; 3],
}

/// The closed air volume a place is in: the vehicle and which of its
/// compartments (0x1403F3700 over every body, the first that has it).
pub(in crate::physics) fn room_in(hulls: &[Hull<'_>], at: [f64; 3]) -> Option<(u32, u32)> {
    hulls.iter().find_map(|hull| {
        let off = [0, 1, 2].map(|k| at[k] - hull.centre[k]);
        // No body's grid is wider than 255 cells each way.
        if off.iter().any(|d| d.abs() > 128.0) {
            return None;
        }
        let r = &hull.turn;
        let local = [0, 1, 2].map(|k| off[0] * r[3 * k] + off[1] * r[3 * k + 1] + off[2] * r[3 * k + 2] + f64::from(hull.from[k]));
        hull.logic.compartment_at(hull.body, local).map(|index| (hull.vehicle, index as u32))
    })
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
