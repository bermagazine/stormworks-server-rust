//! What the players' characters hold in their hands on the host: a loose
//! object (`+8464`) and a vehicle's handles, one for each hand (`+8568`,
//! `+8576`). A remote player's character is moved by its client, but what
//! it holds is pulled here (v1.15.33 `sub_14062E720`, called for every
//! character after its entity tick; the sums are `sw_core::carry`): the
//! host's body of the object goes with it, and a handle's push moves the
//! vehicle and is told to the clients (event 51 `handle_force`, to every
//! peer but the host's).
//!
//! The character's own share of each push is left out: a remote player's
//! capsule is kinematic and Bullet moves it by nothing.
//!
//! Events 23, 24 and 17 change this between ticks (`session::carrying`,
//! `session::handles`); what they do to the bodies waits for the next tick,
//! as the original's physics events do.

use sw_core::carry::{self, Grip, Hands, Held};
use sw_core::space::{BodyId, Wake};
use sw_proto::PoolItem;

use super::{Physics, Vehicle};

/// A handle held: the vehicle, the body and the cell of the component, and
/// the flag it was taken with (`+610`, `+611`).
#[derive(Debug, Clone, Copy, PartialEq)]
struct Handle {
    vehicle: u32,
    body: u32,
    cell: [i32; 3],
    steady: bool,
}

/// The hands of one character's entity.
#[derive(Debug, Clone, Default)]
struct Carrier {
    character: u32,
    /// `+8464`, the object's id, and where it is held in its own frame
    /// (`movable+892`).
    object: Option<(u32, [f32; 3])>,
    /// `+652 == 3`: it is pulled. Sitting down makes the state another, and
    /// getting up does not bring it back.
    pulled: bool,
    /// `+8472..+8492`.
    grip: Grip,
    /// `+9213`, `+9276`: a throw is charged, and for how many ticks.
    throwing: bool,
    charge: i32,
    /// The first hand (`+8568`) and the other (`+8576`).
    hands: [Option<Handle>; 2],
}

#[derive(Debug, Default)]
pub(crate) struct Carrying {
    list: Vec<Carrier>,
    /// The objects whose movable is marked held (`+889`).
    held: Vec<u32>,
    /// Let go with a throw charged: the object, where it was held, the
    /// character and the charge.
    thrown: Vec<(u32, [f32; 3], u32, i32)>,
}

/// What let go by itself in a tick.
#[derive(Debug, Default, PartialEq)]
pub(crate) struct LetGo {
    /// The characters whose object got out of reach, and the object.
    pub(crate) objects: Vec<(u32, u32)>,
    /// The hands (the character, whether the first) whose handle did.
    pub(crate) handles: Vec<(u32, bool)>,
}

impl Carrying {
    fn of(&mut self, character: u32) -> &mut Carrier {
        let i = match self.list.iter().position(|c| c.character == character) {
            Some(i) => i,
            None => {
                self.list.push(Carrier { character, ..Carrier::default() });
                self.list.len() - 1
            }
        };
        &mut self.list[i]
    }
}

/// Event 51 `handle_force` (serializer `sub_1401A3C50`): the vehicle, the
/// body, the force and where it is from the body's centre, in the world's
/// directions.
fn handle_force(vehicle: u32, body: u32, force: [f32; 3], at: [f32; 3]) -> PoolItem {
    let mut bytes = Vec::with_capacity(32);
    bytes.extend(vehicle.to_le_bytes());
    bytes.extend(body.to_le_bytes());
    bytes.extend(force.iter().chain(&at).flat_map(|v| v.to_le_bytes()));
    PoolItem { type_id: 51, body: bytes }
}

impl Physics {
    /// Event 23 with its flag set (`sub_14064BA50`, `sub_1404A0FB0`): the
    /// character takes the object, which lies as `transform` says, by
    /// `point`; `segments` for a drill rod. Whether it did: not when a hand
    /// holds the object already. An object held before is not let go: the
    /// original only forgets it, and its movable stays marked held.
    pub(crate) fn take_object(&mut self, character: u32, object: u32, transform: &[f64; 16], segments: Option<i32>, point: [f32; 3]) -> bool {
        let Some((hands, _)) = self.hands_of(character) else { return false };
        if self.carrying.held.contains(&object) {
            return false;
        }
        self.carrying.held.push(object);
        // A loot crate is marked, but no hand holds it (`movable+888`: the
        // types 18 and 55).
        if matches!(self.movables.body_of(object), Some((_, 18 | 55, _))) {
            return false;
        }
        // By its middle, but a rod taken near an end by that end.
        let mut at = [0.0f32; 3];
        if let Some(segments) = segments {
            let half = segments as f32 * 5.0;
            at[2] = if 0.25 - half >= point[2] {
                0.125 - half
            } else if point[2] >= half - 0.25 {
                half - 0.125
            } else {
                0.0
            };
        }
        let rows = [0, 1, 2].map(|r| [transform[r * 4], transform[r * 4 + 1], transform[r * 4 + 2]]);
        let c = self.carrying.of(character);
        c.object = Some((object, at));
        c.pulled = true;
        c.grip = Grip::of(&rows, hands.yaw);
        true
    }

    /// The character lets go of what it carries (`sub_1404A3A60`), thrown
    /// when a throw was charged: the object it held.
    pub(crate) fn drop_object(&mut self, character: u32) -> Option<u32> {
        let c = self.carrying.list.iter_mut().find(|c| c.character == character)?;
        let (object, point) = c.object.take()?;
        c.pulled = false;
        c.throwing = false;
        let charge = c.charge;
        self.carrying.held.retain(|o| *o != object);
        if charge > 10 {
            self.carrying.thrown.push((object, point, character, charge));
        }
        Some(object)
    }

    /// Event 24 `set_throwing` (`sub_14064BDB0`).
    pub(crate) fn set_throwing(&mut self, character: u32, on: bool) {
        if self.hands_of(character).is_some() {
            self.carrying.of(character).throwing = on;
        }
    }

    /// A creature's mouth holds an object, or no more.
    pub(super) fn hold_object(&mut self, object: u32) {
        self.carrying.held.push(object);
    }

    pub(super) fn release_object(&mut self, object: u32) {
        self.carrying.held.retain(|o| *o != object);
    }

    /// Whether a hand holds the object (`movable+889`): it is not told by
    /// event 80 then (`sub_14053D7D0`).
    pub(crate) fn object_is_held(&self, object: u32) -> bool {
        self.carrying.held.contains(&object)
    }

    /// The objects no longer in the world are held no more: the characters
    /// that held one.
    pub(crate) fn forget_held(&mut self, there: impl Fn(u32) -> bool) -> Vec<u32> {
        if self.carrying.held.is_empty() {
            return Vec::new();
        }
        self.carrying.held.retain(|o| there(*o));
        let mut lost = Vec::new();
        for c in &mut self.carrying.list {
            if c.object.is_some_and(|(o, _)| !there(o)) {
                (c.object, c.pulled) = (None, false);
                lost.push(c.character);
            }
        }
        lost
    }

    /// The characters that carry an object.
    pub(super) fn object_carriers(&self) -> impl Iterator<Item = u32> + '_ {
        self.carrying.list.iter().filter(|c| c.object.is_some()).map(|c| c.character)
    }

    /// Whether an object keeps the character's hands (`+652 == 3`).
    pub(super) fn pulls(&self, character: u32) -> bool {
        self.carrying.list.iter().any(|c| c.character == character && c.pulled && c.object.is_some())
    }

    /// What the character carries.
    pub(crate) fn carried_by(&self, character: u32) -> Option<u32> {
        self.carrying.list.iter().find(|c| c.character == character)?.object.map(|o| o.0)
    }

    /// A hand takes a handle, a connector or a Mag-All (`sub_1404A07B0`,
    /// `sub_1404A0980`); the other hand lets go of the same one.
    pub(crate) fn take_handle(&mut self, character: u32, first: bool, vehicle: u32, body: u32, cell: [i32; 3], steady: bool) {
        if self.hands_of(character).is_none() {
            return;
        }
        let hands = &mut self.carrying.of(character).hands;
        let same = |h: &Option<Handle>| h.is_some_and(|h| (h.vehicle, h.body, h.cell) == (vehicle, body, cell));
        let (mine, other) = if first { (0, 1) } else { (1, 0) };
        if same(&hands[other]) {
            hands[other] = None;
        }
        hands[mine] = Some(Handle { vehicle, body, cell, steady });
    }

    /// A hand (`Some(first)`), or both, let go of the handle
    /// (`sub_1404A0900`, `sub_1404A0AD0`).
    pub(crate) fn drop_handle(&mut self, character: u32, first: Option<bool>) {
        if let Some(c) = self.carrying.list.iter_mut().find(|c| c.character == character) {
            for (i, hand) in c.hands.iter_mut().enumerate() {
                if first.map_or(true, |f| f == (i == 0)) {
                    *hand = None;
                }
            }
        }
    }

    /// The tick of all hands, after the characters' own and the water on
    /// the loose objects, before the step: what was thrown since, the keys
    /// and the charge (`sub_140445A90`), then the pulls. The events for
    /// every client, and what got out of reach.
    pub(crate) fn hands_tick(&mut self, vehicles: &[Vehicle]) -> (Vec<PoolItem>, LetGo) {
        let (mut told, mut gone) = (Vec::new(), LetGo::default());
        if self.carrying.list.is_empty() && self.carrying.thrown.is_empty() {
            return (told, gone);
        }
        for (object, point, character, charge) in std::mem::take(&mut self.carrying.thrown) {
            let (Some((hands, _)), Some((body, _, held))) = (self.hands_of(character), self.held_object(object, point)) else { continue };
            if let Some(push) = carry::throw(hands.position, &held, charge) {
                self.push_held(body, &held, push);
            }
        }
        // The hands of a character that is gone hold nothing. (The original's
        // character of a player who left stays, and holds on; here only its
        // object is kept.)
        for i in (0..self.carrying.list.len()).rev() {
            if self.hands_of(self.carrying.list[i].character).is_none() {
                let c = self.carrying.list.remove(i);
                if let Some((object, _)) = c.object {
                    self.carrying.held.retain(|o| *o != object);
                    gone.objects.push((c.character, object));
                }
                gone.handles.extend([true, false].into_iter().zip(c.hands).filter(|(_, h)| h.is_some()).map(|(first, _)| (c.character, first)));
            }
        }
        for i in 0..self.carrying.list.len() {
            let character = self.carrying.list[i].character;
            let Some((hands, body)) = self.hands_of(character) else { continue };
            let c = &mut self.carrying.list[i];
            // The charge counts in a seat too; the keys turn nothing there.
            c.charge = if c.throwing { c.charge.saturating_add(1) } else { 0 };
            if body.seated {
                c.pulled = false;
            } else if !body.taken && (c.object.is_some() || c.hands.iter().any(Option::is_some)) {
                c.grip.turn(body.buttons);
            }
            let c = c.clone();
            if let (Some((object, point)), true) = (c.object, c.pulled) {
                if !self.pull_object(&hands, &c, object, point) {
                    self.drop_object(character);
                    gone.objects.push((character, object));
                }
            }
            for (k, handle) in c.hands.iter().enumerate() {
                let Some(handle) = handle else { continue };
                if !self.pull_handle(&hands, body.crouched, &c.grip, handle, vehicles, &mut told) {
                    self.drop_handle(character, Some(k == 0));
                    gone.handles.push((character, k == 0));
                }
            }
        }
        (told, gone)
    }

    /// The body of a loose object as the hands feel it, and whether it is a
    /// drill rod.
    fn held_object(&self, object: u32, point: [f32; 3]) -> Option<(BodyId, bool, Held)> {
        let (body, rod, mass) = match self.movables.body_of(object) {
            Some((body, _, mass)) => (body, false, mass),
            None => {
                let rod = self.rods().iter().find(|r| r.id == object)?;
                (rod.body, true, (rod.segments as f64 * sw_core::space::rods::SEGMENT_MASS) as f32)
            }
        };
        Some((body, rod, self.held_body(body, mass, point)?))
    }

    fn held_body(&self, body: BodyId, mass: f32, point: [f32; 3]) -> Option<Held> {
        let (centre, turn) = self.space.pose64(body)?;
        let f = self.space.frame(body)?;
        Some(Held { rows: sw_core::movable::rows_of_turn(turn), centre, velocity: f.velocity.map(|v| v as f32), spin: f.spin.map(|v| v as f32), mass, point })
    }

    fn push_held(&mut self, body: BodyId, held: &Held, (force, at): carry::Push) {
        let at = [0, 1, 2].map(|k| held.centre[k] + f64::from(at[k]));
        self.space.push(body, force.map(f64::from), at, Wake::Always);
    }

    /// Whether the object is still in reach (one whose body is not there
    /// yet is).
    fn pull_object(&mut self, hands: &Hands, c: &Carrier, object: u32, point: [f32; 3]) -> bool {
        let Some((body, rod, held)) = self.held_object(object, point) else { return true };
        let Some(pull) = carry::pull(hands, &held, &c.grip, rod, c.charge) else { return false };
        for push in pull.turning.into_iter().flatten().chain([pull.toward]) {
            self.push_held(body, &held, push);
        }
        self.space.set_spin(body, pull.spin.map(f64::from));
        true
    }

    /// Whether the handle is still there and in reach.
    fn pull_handle(&mut self, hands: &Hands, crouched: bool, grip: &Grip, h: &Handle, vehicles: &[Vehicle], told: &mut Vec<PoolItem>) -> bool {
        if !vehicles.iter().any(|v| v.id == h.vehicle) {
            return false;
        }
        let Some(at) = self.places.of(h.vehicle) else { return false };
        let b = &self.bodies[at];
        let Some(piece) = b.piece_of.get(h.body as usize).and_then(|p| b.pieces.get(*p)) else { return false };
        let (id, com, mass, fixed) = (piece.id, piece.centre, piece.mass as f32, piece.fixed);
        let point = [0, 1, 2].map(|k| h.cell[k] as f32 * 0.25 - com[k] as f32);
        let Some(held) = self.held_body(id, mass, point) else { return false };
        let place = [0, 1, 2].map(|k| {
            let [x, y, z] = held.rows;
            f64::from(point[0]) * x[k] + f64::from(point[1]) * y[k] + f64::from(point[2]) * z[k] + held.centre[k]
        });
        let weight = mass + self.ropes.weight_on(id);
        let Some(pushes) = carry::handle(hands, crouched, &held, place, weight, grip, h.steady) else { return false };
        for (force, at) in pushes {
            told.push(handle_force(h.vehicle, h.body, force, at));
            if !fixed && force.iter().all(|f| f.is_finite()) {
                self.push_held(id, &held, (carry::capped(force, mass, carry::HANDLE_MOST), at));
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::super::characters::{Keys, Live};
    use super::*;

    /// A throw is charged in a seat too (`sub_140445A90` counts `+9276`
    /// before it leaves a seated character); what was held is not pulled
    /// there, nor after getting up.
    #[test]
    fn a_throw_is_charged_in_a_seat_too() {
        let mut physics = Physics::new(None, Vec::new());
        let mut live = Live { id: 7, position: [0.0, 50.0, 0.0], male: true, look: [0.0; 2], seated: false, dead: false, keys: Keys::default(), outfit: 0, npc: false };
        physics.keep_characters(&[live]);
        let mut at = [0.0; 16];
        (0..4).for_each(|i| at[i * 5] = 1.0);
        assert!(physics.take_object(7, 900, &at, None, [0.0; 3]));
        physics.set_throwing(7, true);
        let mut state = |seated: bool, ticks: usize| {
            live.seated = seated;
            physics.keep_characters(&[live]);
            (0..ticks).for_each(|_| drop(physics.hands_tick(&[])));
            let c = &physics.carrying.list[0];
            (c.charge, c.pulled)
        };
        assert_eq!(state(false, 3), (3, true));
        assert_eq!(state(true, 5), (8, false));
        assert_eq!(state(false, 1), (9, false));
        physics.set_throwing(7, false);
        physics.hands_tick(&[]);
        assert_eq!(physics.carrying.list[0].charge, 0);
    }
}

#[cfg(test)]
impl Carrying {
    /// How many things each list has, for the long run.
    pub(crate) fn sizes(&self) -> Vec<(&'static str, usize)> {
        vec![
            ("Carrying.list", self.list.len()),
            ("Carrying.held", self.held.len()),
            ("Carrying.thrown", self.thrown.len()),
        ]
    }
}
