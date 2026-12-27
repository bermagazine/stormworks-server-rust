//! What makes a vehicle fly: the pieces between a pilot's inputs and the
//! forces of wings, rotors, jets and rockets on the vehicle's body.
//!
//! `reference/notes/flight.md` is the reading of the original these
//! follow, formula by formula; it continues `drive_chain.md`, and the
//! pieces here continue [`crate::drive`] in the same way: each is a
//! function over plain numbers - what a component is (worked out once,
//! when the vehicle is built), what it was a tick ago, what comes in, and
//! the body it sits on. Nothing here allocates or looks anything up while
//! a vehicle runs, and nothing knows of the logic or of the physics
//! library.
//!
//! ```text
//! world step      wind at each body                  [`air::wind`]       (sub_1403CBAE0)
//!                 the hull's skin in the air         [`air::hull`]       (sub_14039F8A0)
//! step A          torque islands settle              [`crate::drive::torque`]
//! step B          wing, control surface, rudder      [`surface::tick`]   (sub_1402F2810)
//!                 gyro: four outputs, no force       [`gyro::tick`]      (sub_1402C4A30)
//!                 reaction wheel                     [`gyro::reaction_wheel`] (sub_1402C57D0)
//!                 rocket nozzle, fuel weight, fins   [`rocket::nozzle`], [`rocket::fuel_weight`], [`rocket::fins`] (sub_140349C40)
//!                 liquid rocket                      [`rocket::liquid`]
//!                 jet parts                          [`jet::Chain::tick`] (sub_140264760)
//!                 rotor, propeller: the air it meets [`rotor::inflow`]   (sub_140252240)
//! step C          rotor, propeller: load and thrust  [`rotor::tick`]     (sub_140252E50)
//!                 the jets' shafts                   [`jet::Chain::settle`] (sub_1402689E0)
//! physics step    the forces act; the body is slowed [`air::damping`]
//! after the step  every body's gravity is set anew   [`air::gravity`]    (sub_1404F67E0)
//! ```
//!
//! How that goes is shown by hand in `tests/flight.rs`, for a propeller
//! plane, a helicopter and a solid rocket.
//!
//! Nothing of the note has been compared with the running game. Where a
//! sign, a direction or a size is the note's inference, it is in one named
//! constant or function here, said to be UNVERIFIED, to be turned round
//! when the game shows otherwise:
//!
//! * [`crate::drive::rudder::TURN_DIRECTION`] ([`surface::TURN_DIRECTION`]):
//!   which way an input turns a control surface;
//! * [`surface::reversed`]: when a mirrored surface negates its input;
//! * [`surface::WING_LIFT`], [`surface::WING_FORWARD`]: which way a wing
//!   lifts and which way is its front;
//! * [`crate::drive::propeller::THRUST_DIRECTION`]: which way a rotor or
//!   propeller pushes;
//! * [`rotor::BLADE_MESH_LOADED`]: whether blades halve a rotor's inertia;
//! * [`rotor::CYCLIC_ROLL`], [`rotor::CYCLIC_PITCH`]: which way the cyclic
//!   inputs tilt a rotor;
//! * [`rotor::COUPLE_DIRECTION`]: which way a coaxial rotor twists its
//!   vehicle;
//! * [`air::FACE_OUTWARD`]: that the faces of a hull's skin look outward;
//! * [`jet::afterburner`]: the afterburner's factor, as odd as
//!   it was read;
//! * [`rocket::FIN_DIRECTION`], [`rocket::GIMBAL_DIRECTION`],
//!   [`gyro::WHEEL_DIRECTION`]: which way fins, a liquid rocket's gimbal
//!   and a reaction wheel turn.

pub mod air;
pub mod attributes;
pub mod gyro;
pub mod jet;
pub mod parachute;
pub mod rocket;
pub mod rotor;
pub mod surface;
pub mod wiring;

use crate::drive::{cross, dot, length, scale, BodyFrame, Push, V3};
use crate::space::Wake;

/// A turning moment about a body's centre of mass (newton metres, in the
/// world) as two opposite forces a metre either side of it: what a world
/// that only takes forces at places can be given for a torque.
pub fn couple(torque: V3, body: &BodyFrame, wake: Wake) -> [Push; 2] {
    // An arm across the torque: across whichever of the world's axes the
    // torque is least along.
    let size = length(torque);
    let least = (0..3).min_by(|&a, &b| torque[a].abs().total_cmp(&torque[b].abs())).unwrap_or(0);
    let mut axis = [0.0; 3];
    axis[least] = 1.0;
    let across = cross(torque, axis);
    let arm = if size > 0.0 && length(across) > 0.0 { scale(across, 1.0 / length(across)) } else { [1.0, 0.0, 0.0] };
    // arm x force = half the torque, twice.
    let force = scale(cross(torque, arm), 0.5);
    debug_assert!(dot(force, arm).abs() <= 1e-3 * (1.0 + size));
    [
        Push { force, at: body.point(arm), wake },
        Push { force: scale(force, -1.0), at: body.point(scale(arm, -1.0)), wake },
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::{add, sub};

    #[test]
    fn a_couple_turns_and_does_not_push() {
        let body = BodyFrame::new([3.0, 50.0, -2.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 100.0);
        for torque in [[0.0, 10.0, 0.0], [3.0, -4.0, 12.0], [-7.0, 0.0, 0.0], [0.0; 3]] {
            let [a, b] = couple(torque, &body, Wake::Never);
            assert_eq!(add(a.force, b.force), [0.0; 3]);
            let lever = |p: &Push| [0, 1, 2].map(|i| (p.at[i] - body.centre[i]) as f32);
            let moment = add(cross(lever(&a), a.force), cross(lever(&b), b.force));
            assert!(length(sub(moment, torque)) < 1e-4, "{torque:?}: {moment:?}");
        }
    }
}
