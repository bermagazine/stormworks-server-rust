//! The space under Bullet: what the rapier space's own tests ask, as far
//! as Bullet is to give the same.

use crate::hull::Hull;
use crate::mass::{BodyMass, Solid};
use crate::space::{with_backend, Backend, JointSpec, Space, Wake, CONTACT_SLOP, GRAVITY, STEP};

mod trees;

fn crate_of(mass: f32, lo: [i32; 3], hi: [i32; 3]) -> Hull {
    let mut solid = Vec::new();
    for x in lo[0]..=hi[0] {
        for y in lo[1]..=hi[1] {
            for z in lo[2]..=hi[2] {
                solid.push(Solid { position: [x, y, z], shape: 0 });
            }
        }
    }
    let centre = [0, 1, 2].map(|i| (lo[i] + hi[i]) as f32 * 0.125);
    Hull::of(&[BodyMass { mass, centre, solid, wheels: Vec::new(), reserved: Vec::new(), displaced: None, skin: None, carried: Vec::new(), boxes: Vec::new(), turns: Vec::new() }]).unwrap()
}

const FLOOR: [[f64; 3]; 6] = [[-50.0, 3.0, -50.0], [-50.0, 3.0, 50.0], [50.0, 3.0, 50.0], [-50.0, 3.0, -50.0], [50.0, 3.0, 50.0], [50.0, 3.0, -50.0]];
const UPRIGHT: [f32; 4] = [0.0, 0.0, 0.0, 1.0];

#[test]
fn under_bullet_a_crate_falls_lands_rests_and_is_seen_by_rays() {
    with_backend(Backend::Bullet, || {
        let crate_ = crate_of(100.0, [0, 0, 0], [3, 3, 3]);
        let mut space = Space::new();
        assert_eq!(space.stepped_by(), Backend::Bullet);
        space.add_ground(&FLOOR);
        let body = space.add_vehicle(&crate_, [0.0, 4.5, 0.0], [0.0, 0.1, 0.0, 0.995], false);
        // Three sub-steps a tick: 0.0370 m in the first five ticks.
        for _ in 0..5 {
            space.step();
        }
        let fallen = 4.5 - space.motion(body, crate_.centre).unwrap().position[1];
        assert!((fallen - 0.0370).abs() < 0.0005, "{fallen}");
        for _ in 0..595 {
            space.step();
        }
        let end = space.motion(body, crate_.centre).unwrap();
        eprintln!("physics: bullet space crate rests at {end:?}");
        assert!((end.position[1] - (3.125 - CONTACT_SLOP)).abs() < 0.005, "{end:?}");
        assert!(end.asleep && end.velocity.iter().all(|v| v.abs() < 1e-6), "{end:?}");
        assert_eq!(space.counts(), (1, 0));
        let frame = space.frame(body).unwrap();
        assert_eq!(frame.mass, 100.0);
        // Rays: its top, the floor beside it, the floor through it.
        let top = space.cast_ray([frame.centre[0], 6.0, frame.centre[2]], [0.0, -1.0, 0.0], 10.0, None).unwrap();
        assert!(top.body == Some(body) && (top.distance - (6.0 - (end.position[1] + 0.875))).abs() < 0.01, "{top:?}");
        let floor = space.cast_ray([10.0, 6.0, 10.0], [0.0, -3.0, 0.0], 10.0, None).unwrap();
        assert!(floor.body.is_none() && (floor.distance - 3.0).abs() < 1e-9, "{floor:?}");
        let through = space.cast_ray([frame.centre[0], 6.0, frame.centre[2]], [0.0, -1.0, 0.0], 10.0, Some(body)).unwrap();
        assert!(through.body.is_none() && (through.distance - 3.0).abs() < 1e-9, "{through:?}");
        let (low, high) = space.bounds(body).unwrap();
        assert!((high[1] - low[1] - 1.0).abs() < 0.05, "{low:?} {high:?}");
        assert!(!space.touching(body).is_empty());
        // A push that never wakes is lost on it; one that has changed
        // wakes it.
        let at = frame.centre;
        space.push(body, [0.0, 5000.0, 0.0], at, Wake::Never);
        space.step();
        assert!(space.frame(body).unwrap().asleep);
        for _ in 0..10 {
            space.push(body, [0.0, 2000.0, 0.0], at, Wake::OnChange);
            space.step();
        }
        let lifted = space.frame(body).unwrap();
        assert!(!lifted.asleep && lifted.velocity[1] > 0.5, "{lifted:?}");
        space.remove(body);
        assert_eq!(space.frame(body), None);
        space.step();
    });
}

#[test]
fn under_bullet_a_push_acts_for_one_step_and_turns() {
    with_backend(Backend::Bullet, || {
        let crate_ = crate_of(100.0, [0, 0, 0], [3, 3, 3]);
        let mut space = Space::new();
        let body = space.add_vehicle(&crate_, [0.0, 500.0, 0.0], UPRIGHT, false);
        // The gravity of its height, 500.375 m (`flight.md` 1.2), as
        // every body has it.
        let g = f64::from(crate::flight::air::body_gravity(500.375, [0.0; 3], 10.0));
        let weight = [0.0, 100.0 * g, 0.0];
        for _ in 0..30 {
            let at = space.frame(body).unwrap().centre;
            space.push(body, weight, at, Wake::Always);
            space.step();
        }
        let hanging = space.frame(body).unwrap();
        assert!(hanging.velocity[1].abs() < 1e-9 && (hanging.centre[1] - 500.375).abs() < 1e-9, "{hanging:?}");
        space.step();
        let falling = space.frame(body).unwrap();
        // (Less the air's damping of every body, a tenth a second for a hull.)
        assert!((falling.velocity[1] + g * STEP).abs() < 0.003 * g * STEP, "{falling:?}");
        let at = [falling.centre[0] + 1.0, falling.centre[1], falling.centre[2]];
        space.push(body, weight, at, Wake::Always);
        space.step();
        let turning = space.frame(body).unwrap();
        assert!((turning.spin[2] - 1.0).abs() < 0.01 && turning.spin[0].abs() < 1e-9, "{turning:?}");
        let there = space.velocity_at(body, [turning.centre[0] + 1.0, turning.centre[1], turning.centre[2]]).unwrap();
        assert!((there[1] - turning.velocity[1] - turning.spin[2]).abs() < 1e-9, "{there:?}");
    });
}

#[test]
fn under_bullet_a_hinge_turns_its_way_and_stops_at_its_limit() {
    with_backend(Backend::Bullet, || {
        let base = crate_of(400.0, [0, 0, 0], [7, 0, 7]);
        let arm = crate_of(50.0, [0, 1, 0], [7, 1, 1]);
        let mut space = Space::new();
        space.add_ground(&FLOOR);
        let a = space.add_vehicle(&base, [0.0, 3.0, 0.0], UPRIGHT, true);
        let b = space.add_vehicle(&arm, [0.0, 3.0, 0.0], UPRIGHT, false);
        // About the world's Y, through the middle of the arm's first cell.
        let pivot = [0.0, 0.25, 0.0];
        let axes = [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]];
        let spec = JointSpec {
            slider: false,
            origins: [[0, 1, 2].map(|i| pivot[i] - base.centre[i]), [0, 1, 2].map(|i| pivot[i] - arm.centre[i])],
            axes: [axes, axes],
            limits: Some([-0.5, 0.5]),
        };
        let joint = space.add_joint(a, b, &spec);
        space.drive_joint(joint, true, 100.0, 1.0, true);
        for _ in 0..15 {
            space.step();
        }
        let quarter = space.joint_position(joint).unwrap();
        for _ in 0..105 {
            space.step();
        }
        let end = space.joint_position(joint).unwrap();
        let error = space.joint_error(joint).unwrap();
        eprintln!("physics: bullet space hinge at 0.25 s {quarter:.3}, at 2 s {end:.3}, apart {error:?}");
        assert!((quarter - 0.25).abs() < 0.03 && (end - 0.5).abs() < 0.03, "{quarter} {end}");
        assert!(error[0] < 0.01 && error[1] < 0.01, "{error:?}");
    });
}

/// The propeller of the coordinator's question in isolation: a 10 kg
/// four-blade compound on a limitless hinge driven at -58 rad/s with an
/// impulse of 1000 per sub-step, on a 325 kg box, in no gravity, both
/// libraries through `Space`'s public API. Prints the box's spin about the
/// axis (the reaction), its turn about the other axes, and the blades'
/// spin, every second for 5 s.
#[test]
fn a_propeller_on_a_box_in_no_gravity_under_both_libraries() {
    use crate::space::{Part, Shape, Weight, Wheels};
    for backend in [Backend::Rapier, Backend::Bullet] {
        with_backend(backend, || {
            // A box of 2 x 1 x 3 m, the propeller on its nose (+z).
            let hull = crate_of(325.0, [0, 0, 0], [7, 3, 11]);
            let mut space = Space::new();
            let weight = Weight { mass: 325.0, gravity: 0.0, iterations: 0 };
            let body = space.add_piece(&hull, [0.0, 100.0, 0.0], UPRIGHT, false, Wheels::Discs, weight);
            let axis = [0.0, 0.0, 1.0];
            let blades: Vec<([f64; 3], [f64; 3], [[f64; 3]; 3])> = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]]
                .iter()
                .map(|out: &[f64; 3]| {
                    let across = [axis[1] * out[2] - axis[2] * out[1], axis[2] * out[0] - axis[0] * out[2], axis[0] * out[1] - axis[1] * out[0]];
                    (out.map(|v| v * 0.75), [0.75, 0.02, 0.1], [*out, axis, across])
                })
                .collect();
            let nose = [0.0, 0.0, 1.5 + 0.3];
            let frame = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], axis];
            let part = Part {
                centre: nose,
                shape: Shape::Boxes(blades),
                mass: 10.0,
                inertia: None,
                gravity: 0.0,
                friction: f64::NAN,
                spin_loss: 0.0,
                joint: JointSpec { slider: false, origins: [nose, [0.0; 3]], axes: [frame, frame], limits: None },
                groups: Some((8, 119)),
            };
            let (blade, joint) = space.add_part(body, &part).unwrap();
            let mut line = Vec::new();
            for tick in 1..=300 {
                space.drive_joint(joint, true, 1000.0, -58.0, true);
                space.step();
                if tick % 60 == 0 || tick == 6 || tick == 15 {
                    let (b, p) = (space.frame(body).unwrap(), space.frame(blade).unwrap());
                    // The box's turn away from upright about x and y (its z is
                    // the propeller's axis).
                    let [x, y, z, w] = b.rotation.map(f64::from);
                    let tilt = (2.0 * (x * x + y * y)).clamp(0.0, 1.0).sqrt().asin().to_degrees() * 2.0;
                    line.push(format!(
                        "physics: propeller {backend:?} {}s box spin ({:.3}, {:.3}, {:.3}) rad/s tilt {tilt:.2} deg (z {:.1} deg), blades {:.2} rad/s",
                        tick / 60,
                        b.spin[0],
                        b.spin[1],
                        b.spin[2],
                        (2.0 * z.atan2(w)).to_degrees(),
                        p.spin[2]
                    ));
                }
            }
            for l in &line {
                eprintln!("{l}");
            }
        });
    }
}

/// What the wheels ask of the world under Bullet (`space::wheels`): a
/// crate rests on the floor with a ball of a wheel's group hung under it
/// on a hinge. The wheel's ray meets the crate itself (its own vehicle)
/// and passes the ball; a ghost round the ball, ignoring ball and crate,
/// tells the floor under it with the normal up; the ball is put elsewhere
/// with its speed kept; the hinge's frame on the crate is moved.
#[test]
fn under_bullet_the_wheels_rays_ghosts_and_balls_are_the_originals() {
    use crate::space::{Part, Shape, WHEEL_BALL_GROUPS};
    with_backend(Backend::Bullet, || {
        let crate_ = crate_of(100.0, [0, 0, 0], [3, 3, 3]);
        let mut space = Space::new();
        space.add_ground(&FLOOR);
        let body = space.add_vehicle(&crate_, [0.0, 3.2, 0.0], UPRIGHT, false);
        // The ball beside the crate, its bottom at the crate's.
        let frame = [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]];
        let at = [0.75, -0.3, 0.0];
        let part = Part {
            centre: at,
            shape: Shape::Ball { radius: 0.2 },
            mass: 5.0,
            inertia: None,
            gravity: 1.0,
            friction: 0.001,
            spin_loss: 0.3,
            joint: JointSpec { slider: false, origins: [at, [0.0; 3]], axes: [frame, frame], limits: None },
            groups: Some(WHEEL_BALL_GROUPS),
        };
        let (ball, joint) = space.add_part(body, &part).unwrap();
        let centre = space.frame(ball).unwrap().centre;
        // The world's first ghost, made where it overlaps the floor: the
        // original sets the ghost pair callback only after adding it
        // (`sub_1400F1360`), so this one never hears of the floor while it
        // stays on it.
        let first = space.add_ghost(body, 0.5, [0.0, 3.0, 0.0], &[ball, body]).unwrap();
        let ghost = space.add_ghost(ball, 0.5, centre, &[ball, body]).unwrap();
        for _ in 0..120 {
            space.step();
        }
        assert!(space.ghost_touches(first).is_empty(), "{:?}", space.ghost_touches(first));
        let crate_at = space.frame(body).unwrap().centre;
        // From above the crate: the crate's top. From under the crate down
        // through the ball: the floor, the ball passed, and which object of
        // the ground it is.
        let (top, _) = space.wheel_ray([crate_at[0], crate_at[1] + 2.0, crate_at[2]], [0.0, -1.0, 0.0], 5.0, &[body]).unwrap();
        assert_eq!(top.body, Some(body), "{top:?}");
        let b = space.frame(ball).unwrap().centre;
        let (down, ground) = space.wheel_ray([b[0], b[1] + 0.25, b[2]], [0.0, -1.0, 0.0], 5.0, &[body]).unwrap();
        assert!(down.body.is_none() && (down.distance - (b[1] + 0.25 - 3.0)).abs() < 1e-6, "{down:?} ball at {b:?}");
        assert_eq!(ground.map(|g| (g.id, g.origin)), Some((1, [0.0; 3])));
        // The ghost: the floor under the ball, normal up, the floor's
        // object named.
        space.set_ghost_place(ghost, b);
        space.step();
        let touches = space.ghost_touches(ghost);
        eprintln!("physics: bullet ghost round a wheel's ball at {b:?} touches {touches:?}");
        assert!(
            !touches.is_empty() && touches.iter().all(|t| t.body.is_none() && t.rigid && t.normal[1] > 0.99 && (t.at[1] - 3.0).abs() < 0.01 && t.ground.map(|g| g.id) == Some(1)),
            "{touches:?}"
        );
        // A segment under the crate through the ghost is told the crate,
        // whose owner record the ghost has, and the ball.
        let hits = space.ray_all([b[0], b[1], b[2] - 3.0], [b[0], b[1], b[2] + 3.0], 127, 255);
        assert!(hits.iter().all(|h| !h.ground && (h.body == Some(body) || h.body == Some(ball))), "{hits:?}");
        assert!(hits.iter().any(|h| h.body == Some(body) && (h.point[2] - (b[2] - 0.5)).abs() < 1e-3), "{hits:?} ghost at {b:?}");
        // A friction pad's goes through the ghost and meets the ball alone.
        let pad = space.pad_ray([b[0], b[1], b[2] - 3.0], [b[0], b[1], b[2] + 3.0], 127, 255);
        assert_eq!(pad.iter().map(|(h, _)| h.body).collect::<Vec<_>>(), [Some(ball)]);
        // Put elsewhere, the ball keeps its speed; the hinge's frame moves.
        let before = space.frame(ball).unwrap();
        space.place_body(ball, [before.centre[0], before.centre[1] - 0.05, before.centre[2]]);
        let after = space.frame(ball).unwrap();
        assert!((after.centre[1] - (before.centre[1] - 0.05)).abs() < 1e-9 && after.velocity == before.velocity, "{after:?}");
        space.set_hinge_frame(joint, [at[0], at[1] - 0.05, at[2]], frame);
        for _ in 0..60 {
            space.step();
        }
        // Removing the ball takes its ghost.
        space.remove(ball);
        assert!(space.ghost_touches(ghost).is_empty());
        space.step();
    });
}

/// Under Bullet every mesh of ground is an object of its own with its
/// frame, as the original's tile meshes and sea-floor patches are: a
/// wheel's ray says which it met, and contacts still count all the ground
/// as one.
#[test]
fn under_bullet_each_ground_mesh_is_an_object_with_its_frame() {
    with_backend(Backend::Bullet, || {
        let mut space = Space::new();
        let half = |x0: f64, x1: f64| [[x0, 3.0, -5.0], [x0, 3.0, 5.0], [x1, 3.0, 5.0], [x0, 3.0, -5.0], [x1, 3.0, 5.0], [x1, 3.0, -5.0]];
        let turned = [[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]];
        assert_eq!(space.add_ground_at(&half(-5.0, 0.0), [-2.5, 3.0, 0.0], [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]), 2);
        assert_eq!(space.add_ground_at(&half(0.0, 5.0), [2.5, 3.0, 1.0], turned), 2);
        let (_, left) = space.wheel_ray([-1.0, 4.0, 0.0], [0.0, -1.0, 0.0], 2.0, &[]).unwrap();
        let (hit, right) = space.wheel_ray([1.0, 4.0, 0.0], [0.0, -1.0, 0.0], 2.0, &[]).unwrap();
        assert_eq!(left.map(|g| (g.id, g.origin)), Some((1, [-2.5, 3.0, 0.0])));
        assert_eq!(right.map(|g| (g.id, g.origin, g.axes)), Some((2, [2.5, 3.0, 1.0], turned)));
        assert!(hit.body.is_none() && (hit.distance - 1.0).abs() < 1e-9, "{hit:?}");
        // Its turn: a quarter turn about y.
        let q = right.unwrap().rotation();
        assert!((q[1].abs() - 0.5f64.sqrt()).abs() < 1e-9 && q[0].abs() < 1e-9, "{q:?}");
        // A crate on both halves touches "the ground" once per kind.
        let crate_ = crate_of(100.0, [-2, 0, -1], [1, 1, 1]);
        let body = space.add_vehicle(&crate_, [0.0, 3.3, 0.0], UPRIGHT, false);
        for _ in 0..60 {
            space.step();
        }
        let touching = space.touching(body);
        assert_eq!(touching.iter().filter(|t| !t.1).count(), 1, "{touching:?}");
    });
}
