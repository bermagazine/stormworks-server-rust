//! The world's side of the Mag-All (class 27, `sw_core::logic::misc::Magall`;
//! `reference/notes/misc_classes.md` 3, read in IDA for this):
//!
//! * its ghost, `sub_1402F07B0`: a sphere of radius 0.125 (`btSphereShape`,
//!   0x3FC0000000000000) at the face point, group 544 / mask -1, its own
//!   body ignored (`sub_1400F8CB0`), moved with the body every tick
//!   (`sub_1400F7750`);
//! * taking hold, `sub_1402F0C90` 0x1402F1103..0x1402F14A1: the ghost's
//!   points of the last step in their order (`sub_1400EFB30`, the list
//!   `sub_1400EF780` fills after every step); the first whose object has a
//!   rigid body and is static (mass 0) or of owner type 1, 3 or 6 (mask 74)
//!   gets `event_create_constraint_ball_socket`: pivot A the face point in
//!   the Mag-All's body, pivot B the same world point in the other's frame,
//!   collisions between the two kept (`+16 = 0`), feedback on
//!   (`sub_1400F9490(.., 1)`);
//! * its force, `+520 = |c+80|`, `c+80` the constraint's applied impulse
//!   as `sub_1400F44D0` copies it after every step;
//! * letting go, `sub_1402F1670`: feedback off, the socket destroyed
//!   (`sub_1400F6D60`); also when the other object goes (`sub_1402F1860`);
//! * event 133 `update_magall_state` to every peer but the host.
//!
//! Owner types (`*(obj+192)`): 1 a vehicle's body (`body+608`) and every
//! body of its moving parts, whose record is a copy of the body's with
//! `+16` the component (wheels' balls `comp+872`, doors' leaves `+360`,
//! skis' and other parts' `+328`, pressure plates' spheres `+2344`); 2 set
//! at `+1456` of the character (`sub_140441680`); 3 the world's loose
//! objects (`sub_1404012F0`, `+544`), which are not physics bodies here;
//! 4 the capsule of `sub_1403F7820` (`+592`); 5 a rotor's blades (`+712`);
//! 8 projectiles; 10 fish. Type 6 was not found [?]. The static bodies
//! (the ground, a fixed vehicle) count as mass 0.
//! Under rapier there is no ghost (`Space::add_owned_ghost`), so a Mag-All
//! never takes hold there.

use sw_core::space::{BodyId, BondSpec, Ghost, JointId};
use sw_proto::Event;

use super::welds::Placing;
use super::Physics;
use crate::vehicle::{rotate, Vehicle};

/// The ghost's radius (`sub_1402F07B0`).
pub const GHOST_RADIUS: f64 = 0.125;

/// Whether a body of a vehicle's moving parts is of owner type 1 (a copy
/// of its body's record): all but the blades' bodies (type 5; a water
/// propeller's blades are made by the same class-2 code as a rotor's,
/// `sub_14024FE90` -> `sub_1402505D0`).
fn owner_type_one(parts: &super::parts::Placed, id: BodyId) -> bool {
    parts.bodies().any(|b| b == id) && !parts.blade_bodies().any(|(_, _, b)| b == id)
}

/// One Mag-All of a vehicle in the world.
#[derive(Debug, Default)]
pub(super) struct Held {
    /// Its place among the logic's misc parts.
    index: u32,
    ghost: Option<Ghost>,
    socket: Option<JointId>,
    /// What it holds: the other body, or an anchor put where it took hold
    /// of the ground (`anchor`, removed with the socket).
    other: Option<BodyId>,
    anchor: bool,
    /// What the ghost overlapped first that it can take hold of: the body
    /// (`None`: the ground).
    target: Option<Option<BodyId>>,
}

/// The face point of a Mag-All from its body's centre of mass, as f32 the
/// way `sub_1402F0C90` sums it: `(0.25 vp - com) + 0.25 R offset`.
fn face(m: &sw_core::logic::misc::Magall, centres: &[[f32; 3]]) -> [f32; 3] {
    let com = centres.get(m.body as usize).copied().unwrap_or([0.0; 3]);
    [0, 1, 2].map(|i| (m.voxel[i] as f32 * 0.25 - com[i]) + m.face[i])
}

fn world_point(placing: &Placing, body: u32, local: [f32; 3]) -> Option<[f64; 3]> {
    let piece = placing.piece(body)?;
    let f = placing.space.frame(piece.id)?;
    let turned = rotate(f.rotation, placing.from_piece(body, local.map(f64::from)));
    Some([0, 1, 2].map(|i| f.centre[i] + turned[i]))
}

impl Physics {
    /// The ghosts of a vehicle's Mag-Alls, when it is put into the world.
    pub(super) fn place_magalls(&mut self, at: usize, vehicle: &Vehicle) {
        let Some(logic) = vehicle.logic.as_ref() else { return };
        let mut held = Vec::new();
        for (slot, (index, m)) in logic.misc().magalls().enumerate() {
            let placing = Placing { space: &self.space, body: &self.bodies[at], centres: &vehicle.definition.centres };
            let (Some(piece), Some(centre)) = (placing.piece(m.body).map(|p| p.id), world_point(&placing, m.body, face(m, &vehicle.definition.centres))) else {
                held.push(Held { index, ..Held::default() });
                continue;
            };
            let ghost = self.space.add_owned_ghost(piece, 1 + slot as u32, GHOST_RADIUS, centre, &[piece]);
            held.push(Held { index, ghost, ..Held::default() });
        }
        self.bodies[at].magalls = held;
    }

    /// Before the vehicle's logic ticks: what each ghost overlapped and
    /// what each socket applied.
    pub(super) fn sense_magalls(&mut self, at: usize, vehicle: &mut Vehicle) {
        if self.bodies[at].magalls.is_empty() {
            return;
        }
        let Some(logic) = vehicle.logic.as_mut() else { return };
        let mut held = std::mem::take(&mut self.bodies[at].magalls);
        for h in &mut held {
            // The other object went: let go (`sub_1402F1860`).
            if h.socket.is_some() && h.other.is_some_and(|o| self.space.frame(o).is_none()) {
                self.let_go(h);
                logic.magall_let_go(h.index);
            }
            let impulse = h.socket.and_then(|j| self.space.joint_applied_impulse(j)).unwrap_or(0.0);
            h.target = None;
            if let Some(ghost) = h.ghost {
                for touch in self.space.ghost_touches(ghost) {
                    if !touch.rigid {
                        continue;
                    }
                    // Static (the ground, a fixed body), or of owner type
                    // 1: a vehicle's piece (the ghost does not meet its
                    // own) or the body of one of its moving parts, whose
                    // owner record is a copy of its body's (`+16` the
                    // component: the class-4 disc `sub_1402BC300`, the
                    // doors' and pressure plates' bodies, the skis'); not
                    // the blades of a rotor or a water propeller (both
                    // class 2: one compound, owner record `comp+712` of
                    // type 5, `sub_1402505D0`, mass `comp+664` = 10.0 from
                    // `sub_1402513A0`, so neither static (`obj+8 == 0`)
                    // nor of a type of the mask 74 = {1, 3, 6}). The
                    // per-blade ghosts (owner `comp+672`, type 1, mass 0,
                    // `sub_1400F11E0`: filter 1 / 256) never pair with the
                    // Mag-All's ghost (544 / -1; 1 & 544 = 256 & 544 = 0).
                    let fits = match touch.body {
                        None => true,
                        Some(id) => self.space.is_static(id) || self.bodies.iter().any(|b| b.pieces.iter().any(|p| p.id == id) || owner_type_one(&b.parts, id)),
                    };
                    if fits {
                        h.target = Some(touch.body);
                        break;
                    }
                }
            }
            if let Some(m) = logic.misc_mut().magall_mut(h.index) {
                m.impulse = impulse as f32;
                m.can_hold = h.target.is_some();
            }
        }
        self.bodies[at].magalls = held;
    }

    /// After the vehicle's logic ticked: event 133, the socket made or
    /// destroyed, the ghost moved with the body.
    pub(super) fn work_magalls(&mut self, at: usize, vehicle: &mut Vehicle) -> Vec<Event> {
        let mut told = Vec::new();
        if self.bodies[at].magalls.is_empty() {
            return told;
        }
        let Some(logic) = vehicle.logic.as_mut() else { return told };
        let mut held = std::mem::take(&mut self.bodies[at].magalls);
        for h in &mut held {
            let Some(m) = logic.misc_mut().magall_mut(h.index).copied() else { continue };
            if let Some((attached, force)) = m.announce {
                let body_id = vehicle.definition.body_ids.get(m.body as usize).copied().unwrap_or(0);
                told.push(Event::UpdateMagallState { voxel: m.voxel, vehicle_id: vehicle.id, body_id, attached, force });
            }
            let local = face(&m, &vehicle.definition.centres);
            let placing = Placing { space: &self.space, body: &self.bodies[at], centres: &vehicle.definition.centres };
            let piece = placing.piece(m.body).map(|p| p.id);
            let centre = world_point(&placing, m.body, local);
            let origin = placing.from_piece(m.body, local.map(f64::from));
            match m.request {
                Some(true) => {
                    if let (Some(piece), Some(centre), Some(other)) = (piece, centre, h.target) {
                        // Pivot B: the face's world point in the other's
                        // frame (`sub_1400CBE20`, 0x1402F1172).
                        let (other, pivot, anchor) = match other.and_then(|o| self.space.frame(o).map(|f| (o, f))) {
                            Some((o, f)) => {
                                let d = [0, 1, 2].map(|i| centre[i] - f.centre[i]);
                                let inverse = [-f.rotation[0], -f.rotation[1], -f.rotation[2], f.rotation[3]];
                                (o, rotate(inverse, d), false)
                            }
                            _ => (self.space.add_anchor(centre), [0.0; 3], true),
                        };
                        h.socket = self.space.add_bond(piece, other, &BondSpec::Ball { origins: [origin, pivot] });
                        if let Some(socket) = h.socket {
                            self.space.set_joint_feedback(socket, true);
                        }
                        h.other = Some(other);
                        h.anchor = anchor;
                    }
                }
                Some(false) => self.let_go(h),
                None => {}
            }
            // `sub_1400F7750`: the ghost where the face is now.
            if let (Some(ghost), Some(centre)) = (h.ghost, centre) {
                self.space.set_ghost_place(ghost, centre);
            }
        }
        self.bodies[at].magalls = held;
        told
    }

    /// `sub_1402F1670`'s world part: feedback off, the socket destroyed.
    fn let_go(&mut self, h: &mut Held) {
        if let Some(socket) = h.socket.take() {
            self.space.set_joint_feedback(socket, false);
            self.space.remove_joint(socket);
        }
        if let Some(other) = h.other.take() {
            if std::mem::take(&mut h.anchor) {
                self.space.remove(other);
            }
        }
    }

    /// A vehicle's Mag-Alls let go when it leaves the world.
    pub(super) fn drop_magalls(&mut self, at: usize) {
        let mut held = std::mem::take(&mut self.bodies[at].magalls);
        for h in &mut held {
            self.let_go(h);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sw_proto::Transform;

    /// A plate on four legs with a Mag-All under its middle, facing down,
    /// dropped onto flat ground (put in where it overlaps already, its
    /// ghost - the world's first - would not see the ground: Bullet's
    /// ghost pair callback is set after the first ghost is added):
    /// switched on it takes hold of the ground (output on, event 133 a
    /// tick later), and lets go when switched off.
    /// Owner types: a door's leaf is of type 1 (a copy of its body's
    /// record) and can be taken hold of; a rotor's blades are of type 5.
    #[test]
    fn a_parts_body_is_of_owner_type_one_but_not_the_blades() {
        use sw_core::space::{JointSpec, Space};
        let mut space = Space::new();
        let (a, b, c) = (space.add_anchor([0.0; 3]), space.add_anchor([1.0, 0.0, 0.0]), space.add_anchor([2.0, 0.0, 0.0]));
        let spec = JointSpec { slider: false, origins: [[0.0; 3]; 2], axes: [[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]; 2], limits: None };
        let (j1, j2) = (space.add_joint(a, b, &spec), space.add_joint(a, c, &spec));
        let parts = super::super::parts::Placed::with_door_and_rotor((b, j1), (c, j2));
        assert!(super::owner_type_one(&parts, b), "a door's leaf");
        assert!(!super::owner_type_one(&parts, c), "a rotor's blades");
        assert!(!super::owner_type_one(&parts, a), "not one of its parts");
    }

    #[test]
    fn a_mag_all_on_the_ground_takes_hold_and_lets_go() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let up = "r=\"1,0,0,0,1,0,0,0,1\"";
        let mut blocks = String::new();
        for x in -1..=1 {
            for z in -1..=1 {
                blocks += &format!("<c><o {up}><vp x=\"{x}\" y=\"1\" z=\"{z}\"/></o></c>");
            }
        }
        for (x, z) in [(-1, -1), (-1, 1), (1, -1), (1, 1)] {
            blocks += &format!("<c><o {up}><vp x=\"{x}\" z=\"{z}\"/></o></c>");
        }
        let text = format!(
            "<vehicle><bodies><body unique_id=\"7\"><components>{blocks}\
             <c d=\"magall\"><o r=\"1,0,0,0,-1,0,0,0,-1\"/></c></components></body></bodies></vehicle>"
        );
        let mut catalog = sw_core::definition::Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let mut definition = crate::vehicle::Definition::parse(&text, Some(&mut catalog)).unwrap();
        let logic = definition.logic.take();
        let mut vehicles = vec![Vehicle { transform: Transform { pos: [0.0, 0.6, 0.0], ..Transform::default() }, definition, logic, ..crate::vehicle::tests::small(3) }];
        let mut physics = Physics::new(None, Vec::new());
        if !physics.space.is_bullet() {
            eprintln!("no ghosts under rapier: nothing checked");
            return;
        }
        physics.add_flat_ground([0.0, 0.0], 20.0, 0.0);
        vehicles[0].logic.as_mut().unwrap().set_infinite_batteries(true);
        assert!(physics.add(&mut vehicles[0]));
        let (index, places) = {
            let logic = vehicles[0].logic.as_ref().unwrap();
            let index = logic.misc().magalls().next().unwrap().0;
            (index, logic.misc().list[index as usize].places.clone())
        };
        let mut told = Vec::new();
        let mut run = |physics: &mut Physics, vehicles: &mut Vec<Vehicle>, ticks: std::ops::RangeInclusive<u32>, told: &mut Vec<(u32, Event)>| {
            for tick in ticks {
                for (_, e) in physics.tick_logic(vehicles, tick) {
                    if matches!(e, Event::UpdateMagallState { .. }) {
                        told.push((tick, e));
                    }
                }
                physics.step(vehicles, tick);
            }
        };
        run(&mut physics, &mut vehicles, 1..=30, &mut told);
        assert!(told.is_empty() && !vehicles[0].logic.as_ref().unwrap().on_off(places[1]), "off: nothing");
        vehicles[0].logic.as_mut().unwrap().values_mut().0[places[0] as usize] = true;
        run(&mut physics, &mut vehicles, 31..=60, &mut told);
        let m = *vehicles[0].logic.as_ref().unwrap().misc().magalls().next().unwrap().1;
        eprintln!("physics: mag-all on the ground: {told:?}, force {}", m.force);
        assert!(m.attached && vehicles[0].logic.as_ref().unwrap().on_off(places[1]), "{m:?}");
        assert!(matches!(told[..], [(32, Event::UpdateMagallState { voxel: [0, 0, 0], vehicle_id: 3, body_id: 7, attached: true, force: 0 })]), "{told:?}");
        assert!(m.force < 200.0, "it holds: {}", m.force);
        vehicles[0].logic.as_mut().unwrap().values_mut().0[places[0] as usize] = false;
        told.clear();
        run(&mut physics, &mut vehicles, 61..=63, &mut told);
        assert!(!vehicles[0].logic.as_ref().unwrap().on_off(places[1]));
        assert!(matches!(told[..], [(62, Event::UpdateMagallState { attached: false, .. })]), "{told:?}");
        let _ = index;
    }
}
