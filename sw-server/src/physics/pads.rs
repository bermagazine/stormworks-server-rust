//! The friction pads in the world (`sw_core::drive::pad`, class 55): each
//! pad's ray, what it meets, and the pushes on both sides for the step that
//! follows. Step B of the original's (`sub_140316F40`, v1.15.33), here after
//! every vehicle's tick: nothing a pad reads changes before the step.

use sw_core::drive::pad::{self, Thing};
use sw_core::logic::Logic;
use sw_core::space::BodyId;

use super::parts::{frame_of, object_of, GROUND_OBJECTS};
use super::Physics;
use crate::vehicle::{rotate, Vehicle};

impl Physics {
    /// Every vehicle's friction pads; nothing when none has any. Rapier
    /// tells no ray's every hit: there the pads hold nothing.
    pub(super) fn pads_tick(&mut self, vehicles: &[Vehicle]) {
        let mut next = 0;
        for vehicle in vehicles {
            let Some(logic) = vehicle.logic.as_ref().filter(|l| !l.pads().is_empty()) else { continue };
            let pads = logic.pads();
            let Some(at) = self.body_of(next, vehicle.id) else { continue };
            next = at + 1;
            if vehicle.circles.is_some() {
                continue;
            }
            let mut states = std::mem::take(&mut self.bodies[at].pads);
            states.resize(pads.len(), pad::State::default());
            for (p, state) in pads.iter().zip(&mut states) {
                self.pad_tick(at, p, state, logic);
            }
            self.bodies[at].pads = states;
        }
    }

    fn pad_tick(&mut self, at: usize, p: &pad::Pad, state: &mut pad::State, logic: &Logic) {
        let body = &self.bodies[at];
        let Some(piece) = body.piece_of.get(p.body as usize).and_then(|k| body.pieces.get(*k)) else { return };
        // A body that stands (mass 0) pushes nothing: the pushes are times
        // the lighter side's mass, its own when it is not the heavier.
        if piece.fixed {
            return;
        }
        let (own, group) = (piece.id, piece.group as f32);
        let Some(f) = self.space.frame(own) else { return };
        let arm = rotate(f.rotation, [0, 1, 2].map(|k| f64::from(p.position[k]) - piece.centre[k]));
        let facing = rotate(f.rotation, p.facing.map(f64::from));
        let from = [0, 1, 2].map(|k| f.centre[k] + arm[k]);
        let to = [0, 1, 2].map(|k| from[k] + facing[k] * pad::REACH);
        let met = self.space.pad_ray(from, to, 127, 255).into_iter().find_map(|(hit, ground)| match hit.body {
            Some(id) => (!self.passed_by_pad(at, p.body, id, logic)).then_some((hit, Ok(id))),
            None => ground.filter(|_| hit.ground).map(|g| (hit, Err(g))),
        });
        let Some((hit, what)) = met else {
            state.held = None;
            return;
        };
        let thing = match what {
            Ok(id) => self.thing(id).map(|t| (object_of(Some(id)), t)),
            Err(g) => Some((GROUND_OBJECTS | u64::from(g.id), Thing { centre: g.origin, axes: g.axes, mass: 0.0, velocity: [0.0; 3], spin: [0.0; 3] })),
        };
        let (Some((object, thing)), Some(own_thing)) = (thing, self.thing(own)) else { return };
        let square = [0, 1, 2].map(|k| hit.point[k] - from[k]).iter().map(|d| d * d).sum::<f64>() as f32;
        let Some(pushes) = pad::tick(state, &own_thing, object, &thing, hit.point, square, p.grip, group) else { return };
        self.space.push_beside(own, pushes.own.map(f64::from), hit.point);
        if pad::rouses(state, pushes.own, own_thing.mass, f.asleep) {
            self.space.wake(own);
        }
        if let Ok(id) = what {
            self.space.push_beside(id, pushes.other.map(f64::from), hit.point);
        }
    }

    /// What the ray of a pad on `body` goes through: the moving parts of
    /// that very body whose record names their component, as wheels' balls
    /// and doors' leaves ([`super::parts::Placed::component_body`]), and
    /// characters. The hulls, a class-4 wheel's ball, a ski, a train's bogie
    /// (`sub_140369C50`) and the parts of the vehicle's other bodies are
    /// held on to (0x140316F40: the record's component with the pad's
    /// `+40`).
    pub(super) fn passed_by_pad(&self, at: usize, body: u32, id: BodyId, logic: &Logic) -> bool {
        self.bodies[at].parts.component_body(id, logic.moving(), logic.drive()) == Some(body) || self.character_of_body(id).is_some()
    }

    fn thing(&self, id: BodyId) -> Option<Thing> {
        let f = self.space.frame(id)?;
        let frame = frame_of(f.centre, f.rotation);
        let mass = if self.space.is_static(id) { 0.0 } else { f.mass as f32 };
        Some(Thing { centre: f.centre, axes: frame.axes, mass, velocity: f.velocity.map(|v| v as f32), spin: f.spin.map(|v| v as f32) })
    }
}

#[cfg(test)]
mod tests {
    use crate::physics::Physics;
    use crate::vehicle::{Definition, Vehicle};
    use sw_core::definition::{Catalog, ComponentDefinition, Voxel};
    use sw_core::space::{with_backend, Backend};
    use sw_proto::Transform;

    /// A plate of blocks, `feet` under its corners when named, at `at` in
    /// the frame of a slope of 45 degrees.
    fn plate(catalog: &mut Catalog, id: u32, half: [i32; 2], feet: &str, at: [f64; 3]) -> Vehicle {
        let mut parts = String::new();
        for x in -half[0]..=half[0] {
            for z in -half[1]..=half[1] {
                parts += &format!("<c><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" z=\"{z}\"/></o></c>");
                if !feet.is_empty() && x.abs() == half[0] && z.abs() == half[1] {
                    // Mirrored in y: they look down.
                    parts += &format!("<c d=\"{feet}\" t=\"2\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" y=\"-1\" z=\"{z}\"/></o></c>");
                }
            }
        }
        let fixed = if feet.is_empty() { " is_static=\"true\"" } else { "" };
        let text = format!("<vehicle{fixed}><bodies><body unique_id=\"1\"><components>{parts}</components></body></bodies></vehicle>");
        let mut definition = Definition::parse(&text, Some(catalog)).unwrap();
        let logic = definition.logic.take();
        let (c, half_turn) = (std::f64::consts::FRAC_1_SQRT_2, -std::f32::consts::FRAC_PI_8);
        let transform = Transform { pos: [at[0], 400.0 + c * (at[1] + at[2]), c * (at[2] - at[1])], rot: [half_turn.sin(), 0.0, 0.0, half_turn.cos()] };
        Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(id) }
    }

    /// How far a plate on such feet goes down the slope in five seconds.
    fn slide(feet: &str) -> f64 {
        let mut catalog = Catalog::empty();
        let made = |class| ComponentDefinition { class, mass: 40.0, voxels: vec![Voxel { position: [0; 3], flags: 1, shape: 0 }], ..Default::default() };
        catalog.insert("01_block", made(0));
        catalog.insert("friction_pad", made(55));
        catalog.insert("block", made(0));
        let mut vehicles = vec![plate(&mut catalog, 1, [12, 30], "", [0.0; 3]), plate(&mut catalog, 2, [2, 2], feet, [0.0, 0.51, 0.0])];
        let mut physics = Physics::new(None, Vec::new());
        for v in &mut vehicles {
            assert!(physics.add(v));
        }
        let id = physics.bodies[1].pieces[0].id;
        let start = physics.space.frame(id).unwrap().centre;
        for tick in 0..300 {
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
        }
        let end = physics.space.frame(id).unwrap().centre;
        (0..3).map(|k| (end[k] - start[k]).powi(2)).sum::<f64>().sqrt()
    }

    /// Under Bullet: a plate on four pads stays on a slope of 45 degrees,
    /// where one on four blocks slides off it (as the original's do,
    /// `weapons_truth`).
    #[test]
    fn friction_pads_hold_what_slides_over_them() {
        with_backend(Backend::Bullet, || {
            let (pads, plain) = (slide("friction_pad"), slide("block"));
            println!("pads: went {pads:.4} m; plain {plain:.4} m");
            assert!(pads < 0.15 && plain > 5.0, "{pads} {plain}");
        });
    }
}
