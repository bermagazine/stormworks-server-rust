//! Step C of the laser seekers (`sw_core::logic::seeker`), after every
//! vehicle's tick: they look for the laser spots of this tick, as the
//! original's do (`sub_1404AC420` runs step C of every vehicle after step B
//! of every vehicle, v1.15.33).

use sw_core::space::Space;

use super::Physics;
use crate::vehicle::Vehicle;

/// Whether nothing lies between two points (`sub_1401053D0`, group 127
/// against mask 255): no body is passed, the seeker's own neither.
fn clear(space: &Space, from: [f64; 3], to: [f64; 3]) -> bool {
    let d = [0, 1, 2].map(|k| to[k] - from[k]);
    let length = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    if !(length > 0.0) {
        return true;
    }
    if space.is_bullet() {
        return space.ray_all(from, to, 127, 255).is_empty();
    }
    space.cast_ray(from, d, length, None).is_none()
}

impl Physics {
    /// Every vehicle's laser seekers; nothing when none has any.
    pub(super) fn seekers_tick(&mut self, vehicles: &mut [Vehicle]) {
        let mut next = 0;
        for vehicle in vehicles.iter_mut() {
            if !vehicle.logic.as_ref().is_some_and(|logic| logic.has_seekers()) {
                continue;
            }
            let at = self.body_of(next, vehicle.id);
            next = at.map_or(next, |at| at + 1);
            let frames = at.map(|at| self.body_frames(at));
            let Some(logic) = vehicle.logic.as_mut() else { continue };
            let space = &self.space;
            logic.seek(frames.as_deref(), &self.board.spots_left(), &|from, to| clear(space, from, to));
            if let Some(frames) = frames {
                self.frames = frames;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::physics::Physics;
    use crate::vehicle::{Definition, Vehicle};
    use sw_core::chip::Composite;
    use sw_core::definition::{Catalog, ComponentDefinition, LogicNode, Voxel};
    use sw_core::logic::signal::{Attributes, Radar, Signal};
    use sw_core::logic::Kind;
    use sw_core::space::{with_backend, Backend};
    use sw_proto::Transform;

    fn catalog() -> Catalog {
        let node = |is_output, kind| LogicNode { is_output, kind, position: [0; 3] };
        let made = |class: u32, nodes: Vec<LogicNode>| ComponentDefinition {
            class,
            mass: 5.0,
            voxels: vec![Voxel { position: [0; 3], flags: 1, shape: 0 }],
            node_orientations: vec![0; nodes.len()],
            nodes,
            ..Default::default()
        };
        let mut catalog = Catalog::empty();
        catalog.insert("01_block", ComponentDefinition { mass: 100.0, ..made(0, Vec::new()) });
        // radar_advanced_missile_laser: electric, activate, data, missile,
        // wavelength.
        let nodes = vec![node(false, 4), node(false, 0), node(true, 5), node(true, 5), node(false, 1)];
        catalog.insert("seeker", ComponentDefinition { radar_range: 5000.0, signal: Attributes { radar_type: 2, ..Attributes::default() }, ..made(56, nodes) });
        catalog.insert("beacon", ComponentDefinition { indicator_type: 10, ..made(21, vec![node(false, 0), node(false, 1), node(false, 4)]) });
        catalog
    }

    /// A fixed plate with `more` on it.
    fn vehicle(catalog: &mut Catalog, id: u32, pos: [f64; 3], more: &str) -> Vehicle {
        let text = format!(
            "<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components><c><o r=\"1,0,0,0,1,0,0,0,1\"><vp/></o></c>{more}</components></body></bodies></vehicle>"
        );
        let mut definition = Definition::parse(&text, Some(catalog)).unwrap();
        let mut logic = definition.logic.take();
        if let Some(logic) = &mut logic {
            logic.set_infinite_batteries(true);
        }
        Vehicle { transform: Transform { pos, ..Transform::default() }, definition, logic, ..crate::vehicle::tests::small(id) }
    }

    fn seeker(v: &Vehicle) -> Radar {
        v.logic.as_ref().unwrap().signals().iter().find_map(|s| if let Signal::Radar(r) = s { Some(*r) } else { None }).expect("a seeker")
    }

    /// A beacon switched on or off at a wavelength.
    fn light(v: &mut Vehicle, on: bool, wavelength: f32) {
        let logic = v.logic.as_mut().unwrap();
        let (first, at) = logic.parts().iter().find_map(|p| if let Kind::Indicator { axes, on_off, .. } = p.kind { Some((axes[0], on_off)) } else { None }).expect("a beacon");
        let (bools, numbers, _) = logic.values_mut();
        bools[at as usize] = on;
        numbers[first as usize] = wavelength;
    }

    /// A seeker whose y axis is the world's +z (as the game's laser missile
    /// carries it) sees, in the very tick they light, two beacons of its
    /// wavelength: the one nearer its axis first, each by its distance and
    /// angles from the seeker's own place. One of another wavelength, one
    /// past 60 degrees off its axis and one behind a plate it does not see,
    /// and none when switched off.
    #[test]
    fn a_laser_seeker_sees_the_spots_of_its_wavelength_in_its_cone() {
        with_backend(Backend::Bullet, || {
            let mut catalog = catalog();
            let head = "<c d=\"seeker\"><o r=\"1,0,0,0,0,1,0,-1,0\" m_fov_x=\"0.1\" m_fov_y=\"0.1\"><vp y=\"2\"/></o></c>";
            let beacon = "<c d=\"beacon\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp y=\"1\"/></o></c>";
            let at = [[60.0, 20.0, 100.0], [0.0, 20.0, 200.0], [0.0, 25.0, 200.0], [190.0, 20.0, 100.0], [-30.0, 20.0, 100.0], [-18.0, 20.5, 60.0]];
            let mut vehicles = vec![vehicle(&mut catalog, 1, [0.0, 20.0, 0.0], head)];
            for (k, pos) in at.into_iter().enumerate() {
                vehicles.push(vehicle(&mut catalog, 2 + k as u32, pos, beacon));
            }
            let mut physics = Physics::new(None, []);
            for v in &mut vehicles {
                assert!(physics.add(v));
            }
            let r = seeker(&vehicles[0]);
            assert_eq!((r.radar_type, r.interval), (2, 1));
            {
                let (bools, numbers, _) = vehicles[0].logic.as_mut().unwrap().values_mut();
                bools[r.active as usize] = true;
                numbers[r.wavelength as usize] = 3.2;
            }
            // Beside, ahead, another wavelength, past the cone, and one the
            // last plate stands before.
            for (k, wavelength) in [3.0, 2.6, 4.0, 3.0, 3.0].into_iter().enumerate() {
                light(&mut vehicles[1 + k], true, wavelength);
            }
            physics.tick_logic(&mut vehicles, 1);
            let data = |v: &Vehicle| *v.logic.as_ref().unwrap().composite(r.data);
            let c = data(&vehicles[0]);
            eprintln!("seekers: {:#b} {:?} missile {:?}", c.bools, &c.numbers[..8], &vehicles[0].logic.as_ref().unwrap().composite(r.missile).numbers[..2]);
            assert_eq!(c.bools, 0b11);
            assert!((c.numbers[0] / 200.0 - 1.0).abs() < 0.011 && c.numbers[1].abs() < 0.0011 && c.numbers[2].abs() < 0.0011, "{:?}", &c.numbers[..4]);
            let (far, aside) = ((60.0f32 * 60.0 + 100.0 * 100.0).sqrt(), (60.0f32 / 100.0).atan() / std::f32::consts::TAU);
            assert!((c.numbers[4] / far - 1.0).abs() < 0.011 && (c.numbers[5] - aside).abs() < 0.0011, "{:?}", &c.numbers[4..8]);
            // The first beacon moves 0.1 m up: the line of sight turned by
            // so much times 10000, less a thousandth of its change.
            let (at, _) = (vehicles[2].transform.pos, ());
            assert_eq!(at, [0.0, 20.0, 200.0]);
            assert_eq!(vehicles[0].logic.as_ref().unwrap().composite(r.missile).numbers[..2], [0.0, 0.0]);
            light(&mut vehicles[2], false, 3.0);
            light(&mut vehicles[3], true, 3.0);
            physics.tick_logic(&mut vehicles, 2);
            // From straight ahead to the one 5 m above it: a turn up of
            // 0.004 turns, past what the command holds.
            let c = data(&vehicles[0]);
            assert!(c.bools == 0b11 && (c.numbers[2] - (5.0f32 / 200.0).atan() / std::f32::consts::TAU).abs() < 0.0011, "{:?}", &c.numbers[..4]);
            let missile = vehicles[0].logic.as_ref().unwrap().composite(r.missile);
            assert!(missile.numbers[1] == 1.0 && missile.numbers[0].abs() < 0.2, "{:?}", &missile.numbers[..2]);
            vehicles[0].logic.as_mut().unwrap().values_mut().0[r.active as usize] = false;
            physics.tick_logic(&mut vehicles, 3);
            assert_eq!(data(&vehicles[0]), Composite::default());
        });
    }
}
