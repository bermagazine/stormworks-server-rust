//! What a bomb (object 66, the C4) hangs on: a vehicle's body or a door's
//! leaf on it, another object, or nothing, and then it stands where it was
//! put.
//!
//! Read in v1.15.33. Request 92 (`sub_1406EF370` case 0x5C) sets the
//! movable's collision flags - 5 for one put on nothing, else 4 - and makes
//! a `btFixedConstraint` between the bomb and what it is put on
//! (`sub_1404A4EE0`, `sub_1404A5310`); the world's tick makes a missing one
//! (`sub_1404A6380`). When a vehicle is moved by the host, unloaded or
//! despawned (`sub_1404A58C0`), or the object goes (`sub_1404A5D80`), the
//! bomb is let go of (`sub_1404A5120`, `sub_1404A5510`): its ids are taken
//! off, its flags are 0 and it is roused, so it falls.

use sw_core::movable;
use sw_core::space::movables::{STANDS, TOUCHES_NOTHING};
use sw_core::space::{BodyId, BondSpec, JointId};
use sw_proto::object::{Body as ObjectBody, Bomb, Object};

use super::movables::{matrix_of, pose_of};
use super::Physics;
use crate::vehicle::Vehicle;

/// A bomb's constraint (`+944`) and the body it holds it to.
#[derive(Debug, Clone, Copy)]
pub(super) struct Held {
    #[allow(dead_code)]
    joint: JointId,
    to: BodyId,
}

/// What a bomb's ids name.
enum On {
    Nothing,
    /// A body of a vehicle by its `unique_id`, and the cell of the door on
    /// it.
    Vehicle(u32, u32, Option<[i32; 3]>),
    Object(u32),
}

fn on(bomb: &Bomb) -> On {
    if bomb.vehicle_id != -1 && bomb.body_id != -1 {
        On::Vehicle(bomb.vehicle_id as u32, bomb.body_id as u32, bomb.component.then_some(bomb.component_voxel))
    } else if bomb.unique_id != -1 {
        On::Object(bomb.unique_id as u32)
    } else {
        On::Nothing
    }
}

/// Takes a bomb's ids off (`sub_1404A5510`).
fn let_go(bomb: &mut Bomb) {
    (bomb.vehicle_id, bomb.body_id, bomb.unique_id) = (-1, -1, -1);
    (bomb.component, bomb.component_voxel) = (false, [0; 3]);
}

/// The collision flags of a bomb as it is made.
pub(super) fn flags_of(bomb: &Bomb) -> i32 {
    match on(bomb) {
        On::Nothing => STANDS | TOUCHES_NOTHING,
        _ => TOUCHES_NOTHING,
    }
}

/// Where a body is in its vehicle's document. A bomb names it by its
/// `unique_id` (`body+5156`, read by `sub_140412A10`): request 92 looks it
/// up so (`sub_1404206F0`), as `sub_1404A4EE0` and `sub_1404A6380` do. A
/// body that is not there gets no bomb, as seen on the original.
pub(crate) fn body_index(vehicles: &[Vehicle], vehicle: u32, body: u32) -> Option<u32> {
    let vehicle = vehicles.iter().find(|v| v.id == vehicle)?;
    vehicle.definition.body_ids.iter().position(|id| *id == body).map(|at| at as u32)
}

impl Physics {
    /// Whether a bomb can get its body. It needs no ground under it, as the
    /// other objects do: what it hangs on has it. An object that still waits
    /// for its own is waited for.
    pub(super) fn can_hang(&self, bomb: &Bomb, objects: &[Object]) -> bool {
        let On::Object(target) = on(bomb) else { return true };
        self.body_of_object(target).is_some() || !objects.iter().any(|o| o.id as u32 == target && super::has_movable(o))
    }

    /// Each bomb held to what it is put on, or let go of when that is gone.
    /// After [`Physics::keep_movables`].
    pub(crate) fn hold_bombs(&mut self, objects: &mut [Object], vehicles: &[Vehicle]) {
        for object in objects {
            let ObjectBody::Bomb { bomb, .. } = &mut object.body else { continue };
            let Some(i) = self.movables.list.place(object.id as u32) else { continue };
            let (body, held) = (self.movables.list[i].body, self.movables.list[i].held);
            if held.is_some_and(|held| self.space.frame(held.to).is_some()) {
                continue;
            }
            let to = match on(bomb) {
                _ if held.is_some() => None,
                On::Nothing => continue,
                // The body itself where there is no door at the cell.
                On::Vehicle(vehicle, on, door) => body_index(vehicles, vehicle, on).and_then(|on| door.and_then(|voxel| self.door_leaf(vehicles, vehicle, on, voxel)).or_else(|| self.piece_of_body(vehicle, on))),
                On::Object(target) => self.body_of_object(target),
            };
            // What it hung on is gone, or went between the request and now.
            let Some(to) = to.filter(|to| *to != body) else {
                let_go(bomb);
                self.movables.list[i].held = None;
                self.space.set_movable_flags(body, 0);
                continue;
            };
            let (Some((at, turn)), Some((centre, rotation))) = (self.space.pose64(body), self.pose_now(to)) else { continue };
            // The bomb's frame is its own; the other's is where the bomb is
            // in it.
            let (rows, axes) = (movable::rows_of_turn(turn), movable::rows_of_turn(rotation));
            let within = |v: [f64; 3]| axes.map(|a| v[0] * a[0] + v[1] * a[1] + v[2] * a[2]);
            let origin = within([0, 1, 2].map(|k| at[k] - centre[k]));
            let spec = BondSpec::Frames { origins: [[0.0; 3], origin], rows: [[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], rows.map(within)] };
            if let Some(joint) = self.space.add_bond(body, to, &spec) {
                self.movables.list[i].held = Some(Held { joint, to });
            }
        }
    }

    /// Where the rigid body of an object is, as the game's 4x4.
    pub(crate) fn object_frame(&self, id: u32) -> Option<[f64; 16]> {
        let (at, turn) = self.pose_now(self.body_of_object(id)?)?;
        Some(matrix_of(at, turn))
    }

    /// Where the leaf of the door at a cell of a vehicle's body is.
    pub(crate) fn door_leaf_frame(&self, vehicles: &[Vehicle], vehicle: u32, body: u32, voxel: [i32; 3]) -> Option<[f64; 16]> {
        let (at, turn) = self.pose_now(self.door_leaf(vehicles, vehicle, body, voxel)?)?;
        Some(matrix_of(at, turn))
    }

    /// The component's own body (`vt+184`, `+368`): only the doors of the
    /// classes 13, 29, 50 and 51 have one.
    fn door_leaf(&self, vehicles: &[Vehicle], vehicle: u32, body: u32, voxel: [i32; 3]) -> Option<BodyId> {
        let logic = vehicles.iter().find(|v| v.id == vehicle)?.logic.as_ref()?;
        let door = logic.moving().door_at(body, voxel)?;
        self.bodies.iter().find(|b| b.vehicle == vehicle)?.parts.door_leaf(door)
    }

    fn piece_of_body(&self, vehicle: u32, body: u32) -> Option<BodyId> {
        let b = self.bodies.iter().find(|b| b.vehicle == vehicle)?;
        b.pieces.get(*b.piece_of.get(body as usize)?).map(|p| p.id)
    }

    /// The body a bomb is put on: of a movable, a character's standing
    /// capsule or an animal of the sea; a creature's is not looked at
    /// (`sub_1404A5310`).
    fn body_of_object(&self, id: u32) -> Option<BodyId> {
        self.movables.body_of(id).map(|(body, ..)| body).or_else(|| self.character_standing(id)).or_else(|| self.animals.of(id).map(|a| a.body))
    }

    /// A body's place and turn as the world left them: a seated character's
    /// capsule is where Bullet has it.
    fn pose_now(&self, body: BodyId) -> Option<([f64; 3], [f64; 4])> {
        match self.space.ragdoll_bone(body) {
            Some((m, _)) => Some(pose_of(&m)),
            None => self.space.pose64(body),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sw_core::space::{with_backend, Backend};
    use sw_proto::object::Item;

    fn bomb(id: i32, at: [f64; 3], on: (i32, i32, i32)) -> Object {
        let bomb = Bomb { vehicle_id: on.0, body_id: on.1, unique_id: on.2, body_offset: [0.0; 3], component: false, component_voxel: [0; 3] };
        Object::new(id, ObjectBody::Bomb { item: Item { item: 31, uses: 1, ..Item::EMPTY }, bomb }, matrix_of(at, [0.0, 0.0, 0.0, 1.0]))
    }

    fn place(physics: &Physics, id: u32) -> [f64; 3] {
        let (t, _, _) = physics.movable_state(id).unwrap();
        [t[12], t[13], t[14]]
    }

    fn run(physics: &mut Physics, loose: &mut [Object], vehicles: &mut [Vehicle], ticks: u32) {
        for tick in 0..ticks {
            physics.keep_movables(loose);
            physics.hold_bombs(loose, vehicles);
            physics.movables_tick(vehicles);
            physics.step(vehicles, tick);
        }
    }

    /// Under Bullet: a bomb put on nothing hangs in the air for good; one
    /// put on a falling object goes with it and falls on when that is gone;
    /// both are found by a round's ray and a blast.
    #[test]
    fn a_bomb_stands_in_the_air_or_goes_with_what_it_is_on() {
        with_backend(Backend::Bullet, || {
            let mut physics = Physics::new(None, Vec::new());
            let glowstick = Object::new(7, ObjectBody::Other(71), matrix_of([20.0, 900.0, 0.0], [0.0, 0.0, 0.0, 1.0]));
            let mut loose = vec![bomb(1, [0.0, 900.0, 0.0], (-1, -1, -1)), glowstick, bomb(2, [20.5, 900.0, 0.0], (-1, -1, 7))];
            run(&mut physics, &mut loose, &mut [], 120);
            assert_eq!(place(&physics, 1), [0.0, 900.0, 0.0]);
            let (stick, held) = (place(&physics, 7), place(&physics, 2));
            assert!(stick[1] < 885.0, "{stick:?}");
            let apart = (0..3).map(|k| (stick[k] - held[k]).powi(2)).sum::<f64>().sqrt();
            assert!((apart - 0.5).abs() < 0.01, "{apart}");
            for (id, at) in [(1, [0.0, 900.0, 0.0]), (2, held)] {
                let rays = physics.space.ray_all([at[0], at[1] + 2.0, at[2]], [at[0], at[1] - 2.0, at[2]], 127, 3215);
                assert!(rays.iter().any(|h| h.body.and_then(|b| physics.movable_of_body(b)) == Some((id, 66))), "{id}: {rays:?}");
                let met = physics.space.sphere_overlaps(at, 2.0, 127, 255);
                assert!(met.iter().flatten().any(|b| physics.movable_of_body(*b) == Some((id, 66))));
            }
            loose.remove(1);
            run(&mut physics, &mut loose, &mut [], 60);
            let ObjectBody::Bomb { bomb, .. } = &loose[1].body else { unreachable!() };
            assert_eq!((bomb.vehicle_id, bomb.body_id, bomb.unique_id), (-1, -1, -1));
            assert!(place(&physics, 2)[1] < held[1] - 15.0, "it falls on");
            assert_eq!(place(&physics, 1), [0.0, 900.0, 0.0]);
        });
    }

    /// Under Bullet: a bomb whose object has no body yet waits for it, and
    /// then hangs on it.
    #[test]
    fn a_bomb_waits_for_the_body_of_its_object() {
        with_backend(Backend::Bullet, || {
            let mut physics = Physics::new(None, Vec::new());
            let glowstick = Object::new(7, ObjectBody::Other(71), matrix_of([20.0, 900.0, 0.0], [0.0, 0.0, 0.0, 1.0]));
            let mut loose = vec![bomb(2, [20.5, 900.0, 0.0], (-1, -1, 7)), glowstick];
            run(&mut physics, &mut loose, &mut [], 1);
            assert!(physics.movable_state(2).is_none());
            run(&mut physics, &mut loose, &mut [], 60);
            let ObjectBody::Bomb { bomb, .. } = &loose[0].body else { unreachable!() };
            assert_eq!(bomb.unique_id, 7);
            let (stick, held) = (place(&physics, 7), place(&physics, 2));
            let apart = (0..3).map(|k| (stick[k] - held[k]).powi(2)).sum::<f64>().sqrt();
            assert!(stick[1] < 896.0 && (apart - 0.5).abs() < 0.01, "{stick:?} {held:?}");
        });
    }

    /// Under Bullet: a bomb on a falling vehicle keeps its place on it, and
    /// is let go of when the vehicle is taken out of the world.
    #[test]
    fn a_bomb_goes_with_its_vehicle_until_that_is_gone() {
        with_backend(Backend::Bullet, || {
            use sw_core::definition::{Catalog, ComponentDefinition, Voxel};
            let mut catalog = Catalog::empty();
            catalog.insert("01_block", ComponentDefinition { mass: 100.0, voxels: vec![Voxel { position: [0; 3], flags: 1, shape: 0 }], ..Default::default() });
            let blocks: String = (0..5).map(|x| format!("<c><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\"/></o></c>")).collect();
            let text = format!("<vehicle><bodies><body unique_id=\"1\"><components>{blocks}</components></body></bodies></vehicle>");
            let mut definition = crate::vehicle::Definition::parse(&text, Some(&mut catalog)).unwrap();
            let logic = definition.logic.take();
            let transform = sw_proto::Transform { pos: [0.0, 900.0, 0.0], ..sw_proto::Transform::default() };
            let mut vehicles = vec![Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(5) }];
            let mut physics = Physics::new(None, Vec::new());
            assert!(physics.add(&mut vehicles[0]));
            let start = physics.space.frame(physics.piece_of_body(5, 0).unwrap()).unwrap().centre;
            let mut loose = vec![bomb(1, [start[0], start[1] + 0.3, start[2]], (5, 1, -1))];
            run(&mut physics, &mut loose, &mut vehicles, 90);
            let now = physics.space.frame(physics.piece_of_body(5, 0).unwrap()).unwrap().centre;
            let on = place(&physics, 1);
            assert!(now[1] < start[1] - 8.0, "{now:?}");
            assert!((on[1] - now[1] - 0.3).abs() < 0.01 && (on[0] - now[0]).abs() < 0.01, "{on:?} {now:?}");
            physics.remove(5);
            vehicles.clear();
            run(&mut physics, &mut loose, &mut vehicles, 60);
            assert!(place(&physics, 1)[1] < on[1] - 10.0);
            let ObjectBody::Bomb { bomb, .. } = &loose[0].body else { unreachable!() };
            assert_eq!((bomb.vehicle_id, bomb.body_id), (-1, -1));
        });
    }
}
