//! The air and what it does to a whole body: how thick it is at a
//! height, how gravity goes with height, the wind, how a body is slowed,
//! and the lift and drag of a hull's skin (`flight.md`, 1 and 2).
//!
//! Everything here is a function of plain numbers. Two of them are for
//! the world to use on every body after each step, which is not done
//! here: [`gravity`] (the original rewrites every body's gravity each
//! tick, `sub_1404F67E0`) and [`damping`] (`sub_14039BEC0`).

use std::collections::BTreeMap;

use crate::definition::VOXEL;
use crate::drive::{add, cross, dot, length, scale, sub, BodyFrame, V3};
use crate::hull::Hull;
use crate::space::STEP;

/// Above this height, in metres, there is no air (f64 @0x1409ADDD8).
pub const CEILING: f64 = 40_000.0;
/// The air thins by this much of itself for each metre (0x1409AD23C), to
/// this power (0x1409ADD58).
const THINNING: f32 = 2.2413793e-5;
const THINNING_POWER: f32 = 5.3595023;

/// How thick the air is at the height `y`: 1 at sea level, 0.886 at a
/// kilometre, 0.257 at ten, nothing above forty. More than 1 below the
/// sea's level; the original has no limit there either.
///
/// Wings and control surfaces take it at the place their force acts,
/// rotors, propellers, the hull's skin, the damping and solid rockets at
/// the body's centre of mass.
pub fn air(y: f64) -> f32 {
    if y <= CEILING {
        (1.0 - y as f32 * THINNING).max(0.0).powf(THINNING_POWER)
    } else {
        0.0
    }
}

/// What a rocket's fins, the weight of its fuel and the weight of fluids
/// and ammunition go by instead: 1 at sea level, falling evenly to
/// nothing at forty kilometres.
pub fn fading(y: f64) -> f32 {
    (1.0 - y / CEILING).clamp(0.0, 1.0) as f32
}

/// What jets go by - exhaust, fan and ram air: falling evenly to nothing
/// at 26 667 m (1.5 @0x1409ADA68).
pub fn jet_air(y: f64) -> f32 {
    (1.0 - y * 1.5 / CEILING).clamp(0.0, 1.0) as f32
}

/// The radius gravity falls off with, in metres (f64 @0x1409ADE58).
const RADIUS: f64 = 138_750.0;

/// The acceleration of gravity, downward in m/s2, for a body at the
/// height `y` that moves with `velocity` (`sub_1401CDE50`): 10 at the
/// sea's level, 9.832 a kilometre up, 5.025 at forty - and less the
/// faster the body goes sideways, which is the game's orbit: weightless at
/// 502 m/s at forty kilometres, and pushed **upward** when faster (the
/// original does not stop at nothing).
///
/// The original sets this on every body with a mass after each physics
/// step, times a tenth of the body's own gravity ([`body_gravity`]).
pub fn gravity(y: f64, velocity: V3) -> f64 {
    let t = (y / CEILING).clamp(0.0, 1.0);
    let sideways = (velocity[0] * velocity[0] + velocity[2] * velocity[2]).sqrt();
    let ratio = RADIUS / (y + RADIUS);
    f64::from(crate::constants::get().gravity) * ratio * ratio - (1.0 + 0.01 * f64::from(sideways)) * t
}

/// What a body's gravity is to be set to, downward: [`gravity`] in tenths
/// of `own`, the gravity the body was made with (10 for a vehicle's body,
/// the value of the mass-ratio rule for a light part on a joint).
pub fn body_gravity(y: f64, velocity: V3, own: f32) -> f32 {
    (gravity(y, velocity) / 10.0) as f32 * own
}

/// The wind at a body (`sub_1401D81F0`, without the weather's storm
/// cells): `direction` is the weather's angle in radians, `strength` 0 to
/// 1, `shelter` how much of it the surroundings keep off, 0 to 1. Between
/// 0.01 and 40 m/s at sea level, level, thinning with the air.
///
/// The wind is never a force of its own: it is taken off a body's speed
/// where the hull's skin, wings, rotors, fins and parachutes work out
/// theirs. The damping does not know of it.
pub fn wind(direction: f32, strength: f32, shelter: f32, y: f64) -> V3 {
    let speed = (strength * 0.3999 + 0.0001) * 100.0 * air(y) * (1.0 - shelter.clamp(0.0, 1.0));
    [-direction.sin() * speed, 0.0, direction.cos() * speed]
}

/// `D` for a body whose water is inactive - no face looking down, no
/// cells, or carried - in the water and out of it, kept once written
/// (`sub_14039C300` 0x14039ca0b; `read_water.md` 3.1).
pub const DRAG_WITHOUT_HULL: f32 = 0.4;

/// What a body loses of its speed and of its spin in a second, as shares
/// of them (`physics_overview.md`, 4.4): the arguments of Bullet's
/// `setDamping`, by which a step takes `(1 - share) ^ (1 / 60)`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Damping {
    pub linear: f32,
    pub angular: f32,
}

/// The damping of a vehicle body (`sub_14039BEC0`, `read_aero.md` 1.3) at
/// the height `y` of its frame moving at `speed` m/s, from what its water's
/// worker left: `d` its damping field (`B+2772`: 0 as made, 0.4 while
/// inactive, `0.2 + 0.4 V / total` in the water for a compact body),
/// `buoyant` the buoyancy damping (`B+2768`) and `spin` the spin's share
/// above 50 m/s (`B+2776`). Above 500 m/s the speed is taken even where
/// there is no air.
///
/// ```text
/// linear  = 1 - (1 - air(y) max(0.1, d)) (1 - hs)     hs = (v2 - 250000) / 750000 above 500 m/s
/// angular = max(0.1, 0.1 buoyant, spin)
/// ```
pub fn damping(y: f64, speed: f32, d: f32, buoyant: f32, spin: f32) -> Damping {
    let fast = if speed * speed > 250_000.0 { (speed * speed - 250_000.0) / 750_000.0 } else { 0.0 };
    let linear = 1.0 - (1.0 - air(y) * d.max(0.1)) * (1.0 - fast);
    Damping { linear: linear.clamp(0.0, 1.0), angular: (0.1f32).max(0.1 * buoyant).max(spin) }
}

impl Damping {
    /// The force, at the centre of mass, that takes from a body of `mass`
    /// moving with `velocity` in one step what the linear damping takes:
    /// for a world that has no such damping of its own.
    pub fn slowing(&self, velocity: V3, mass: f32) -> V3 {
        let kept = (1.0 - f64::from(self.linear)).max(0.0).powf(STEP);
        scale(velocity, mass * ((kept - 1.0) / STEP) as f32)
    }
}

/// Below this speed through the air, in m/s, no wing or fin feels it
/// (0x1409ADED0; the hull's skin has `air_speed_threshold` of
/// [`crate::constants`] for it, the same number).
pub const AIR_SPEED_THRESHOLD: f32 = 15.0;

/// UNVERIFIED (`flight.md`, 2.2, "not read"): that the direction stored
/// with a face of the skin is the way out of the hull, when 1. The lift -
/// only on faces that look up - says so.
pub const FACE_OUTWARD: f32 = 1.0;

/// The air on one face of a hull's skin (`sub_14039F8A0`), in newtons at
/// sea level: `normal` is the way the face looks, in the world, `area` in
/// m2, `velocity` how the face moves through the air (the wind taken
/// off), `length` the hull's extent along its z in metres. Nothing at or
/// below 15 m/s.
///
/// Three things, with the game's default constants: a viscous drag
/// against the motion on every face, small until 50 m/s and then growing
/// fast; a pressure along the face's inward normal, on a face that meets
/// the air and - weaker, and inward as well, so that it pushes a lee face
/// forward - on one that does not; and a lift along the normal of every
/// face that looks up, strongest when the air passes along it, of at most
/// 625 N/m2.
pub fn face(normal: V3, area: f32, velocity: V3, length: f32) -> V3 {
    let game = crate::constants::get();
    let speed2 = dot(velocity, velocity);
    if !(speed2 > game.air_speed_threshold * game.air_speed_threshold) {
        return [0.0; 3];
    }
    let speed = speed2.sqrt();
    let along = scale(velocity, 1.0 / speed);
    let e = speed - game.air_speed_threshold;
    let c = dot(along, normal);
    let high = game.air_high_speed_threshold;
    let fast = (speed - high).max(0.0) * game.air_high_speed_factor_scale + 1.0;
    let friction = (20.0 / (e * length * 55248.621 + 10.0) + 1.5) * 0.00075;
    let mut force = scale(along, -(game.viscous_air_resistance * game.air_density * friction * area * e * e) * game.air_drag_factor * fast);
    let pressure = if c > 0.0 {
        c.powf(game.air_falloff_power_pressure) * (e * e * game.air_drag_factor_quadratic_pressure + e * game.air_drag_factor_linear_pressure)
    } else {
        // "Suction": along the inward normal like the pressure.
        c.abs().powf(game.air_falloff_power_suction) * (e * e * game.air_drag_factor_quadratic_suction + e * game.air_drag_factor_linear_suction)
    };
    force = add(force, scale(normal, -pressure * area));
    let up = normal[1].clamp(0.0, 1.0);
    add(force, scale(normal, (1.0 - c.abs()) * up * (e * e).min(high * high) * area * game.lift_force))
}

/// A piece of a hull's skin: faces that look the same way, taken as one.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Face {
    /// Where it is, from the body's centre of mass, in the body's frame.
    pub at: V3,
    /// Which way it looks, in the body's frame.
    pub normal: V3,
    /// In m2.
    pub area: f32,
}

/// The skin of a hull: the faces of its cells that have no cell beyond
/// them, gathered by direction in blocks of `block` cells a side (the
/// original keeps them in a tree and takes whole nodes of it; 4 is a
/// metre). With it comes the hull's extent along z, in metres, which
/// [`hull`] wants.
///
/// A first reading: every cell is a cube, so slopes are steps - a quarter
/// of a square metre of roof for each metre of a 45 degree slope's rise,
/// where the original has faces that look along the slope - and the space
/// a hull encloses counts as filled, as it does for floating.
pub fn skin(hull: &Hull, block: i32) -> (Vec<Face>, f32) {
    let voxel = f64::from(VOXEL);
    let cells: crate::hash::HashSet<[i32; 3]> =
        hull.cells.iter().map(|c| [0, 1, 2].map(|i| (f64::from(c[i]) / voxel).round() as i32)).collect();
    let block = block.max(1);
    let one = VOXEL * VOXEL;
    // By block and direction: area, and the sum of the places times it.
    let mut pieces: BTreeMap<([i32; 3], usize), (f32, [f64; 3])> = BTreeMap::new();
    const WAYS: [[i32; 3]; 6] = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]];
    let mut ordered: Vec<[i32; 3]> = cells.iter().copied().collect();
    ordered.sort_unstable();
    for cell in ordered {
        for (way, step) in WAYS.iter().enumerate() {
            if cells.contains(&[cell[0] + step[0], cell[1] + step[1], cell[2] + step[2]]) {
                continue;
            }
            let piece = pieces.entry((cell.map(|v| v.div_euclid(block)), way)).or_insert((0.0, [0.0; 3]));
            piece.0 += one;
            for i in 0..3 {
                piece.1[i] += (f64::from(cell[i]) + 0.5 * f64::from(step[i])) * voxel * f64::from(one);
            }
        }
    }
    let faces = pieces
        .into_iter()
        .map(|((_, way), (area, sum))| Face {
            at: [0, 1, 2].map(|i| (sum[i] / f64::from(area) - hull.centre[i]) as f32),
            normal: WAYS[way].map(|v| v as f32 * FACE_OUTWARD),
            area,
        })
        .collect();
    (faces, (hull.bounds.1[2] - hull.bounds.0[2] + 1) as f32 * VOXEL)
}

/// What the air does to a hull in a tick: a force at the centre of mass
/// and a turning moment about it, both in the world.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HullForce {
    pub force: V3,
    pub torque: V3,
}

/// The air on the skin of a body (`sub_14039F600`, summed as
/// `sub_14039BEC0` does): nothing while the body's centre moves through
/// the air slower than 15 m/s, and nothing where there is no air. `faces`
/// and `length` are [`skin`]'s; the part of a hull that is under water is
/// the caller's to leave out.
pub fn hull(faces: &[Face], body: &BodyFrame, wind: V3, length: f32) -> Option<HullForce> {
    let moving = sub(body.velocity, wind);
    let thick = air(body.centre[1]);
    let threshold = crate::constants::get().air_speed_threshold;
    if dot(moving, moving) < threshold * threshold || thick <= 0.0 {
        return None;
    }
    let (mut force, mut torque) = ([0.0f32; 3], [0.0f32; 3]);
    for piece in faces {
        let rel = body.turn(piece.at);
        let one = face(body.turn(piece.normal), piece.area, sub(body.velocity_at(rel), wind), length);
        force = add(force, one);
        torque = add(torque, cross(rel, one));
    }
    Some(HullForce { force: scale(force, thick), torque: scale(torque, thick) })
}

/// How fast a body goes through the air.
pub fn airspeed(body: &BodyFrame, wind: V3) -> f32 {
    length(sub(body.velocity, wind))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mass::{BodyMass, Solid};

    #[test]
    fn the_air_thins_with_height_as_the_note_lists() {
        // flight.md 1.1.
        for (y, thick) in [(0.0, 1.0), (500.0, 0.941), (1000.0, 0.886), (2000.0, 0.782), (5000.0, 0.529), (10_000.0, 0.257), (20_000.0, 0.041), (30_000.0, 0.0025)]
        {
            assert!((air(y) - thick).abs() < 0.0006, "{y}: {}", air(y));
        }
        assert_eq!((air(40_000.5), air(1e9)), (0.0, 0.0));
        assert!(air(40_000.0) > 0.0 && air(40_000.0) < 1e-4 && air(-100.0) > 1.0);
        // The other two fall evenly.
        assert_eq!((fading(0.0), fading(10_000.0), fading(40_000.0), fading(90_000.0), fading(-5.0)), (1.0, 0.75, 0.0, 0.0, 1.0));
        assert_eq!((jet_air(0.0), jet_air(8000.0), jet_air(26_667.0), jet_air(-5.0)), (1.0, 0.7, 0.0, 1.0));
    }

    #[test]
    fn gravity_falls_with_height_and_with_speed_sideways() {
        // flight.md 1.2.
        for (y, g) in [(0.0, 10.0), (1.0, 9.9998), (100.0, 9.983), (1000.0, 9.832), (5000.0, 9.191), (10_000.0, 8.451), (40_000.0, 5.025), (100_000.0, 2.377)] {
            assert!((gravity(y, [0.0; 3]) - g).abs() < 0.0006, "{y}: {}", gravity(y, [0.0; 3]));
        }
        // Speed sideways counts, up and down does not, and none of it at
        // the sea's level.
        assert!((gravity(1000.0, [60.0, 0.0, 80.0]) - 9.807).abs() < 0.0006);
        assert_eq!(gravity(1000.0, [0.0, -300.0, 0.0]), gravity(1000.0, [0.0; 3]));
        assert_eq!(gravity(0.0, [900.0, 0.0, 0.0]), 10.0);
        // Weightless at 502 m/s at forty kilometres and at 238 at a
        // hundred; faster, and the body is lifted.
        assert!(gravity(40_000.0, [502.5, 0.0, 0.0]).abs() < 0.01 && gravity(100_000.0, [0.0, 0.0, 237.7]).abs() < 0.01);
        assert!(gravity(50_000.0, [900.0, 0.0, 0.0]) < -3.0);
        // A body made with another gravity keeps its share.
        assert!((body_gravity(1000.0, [0.0; 3], 10.0) - 9.832).abs() < 0.0006 && (body_gravity(1000.0, [0.0; 3], 2.5) - 2.458).abs() < 0.0006);
    }

    #[test]
    fn wind_is_level_and_thins_with_the_air() {
        // Full strength, straight along z: 40 m/s at sea level.
        let blowing = wind(0.0, 1.0, 0.0, 0.0);
        assert!(blowing[0].abs() < 1e-6 && blowing[1] == 0.0 && (blowing[2] - 40.0).abs() < 1e-3, "{blowing:?}");
        // A quarter turn on: toward -x. Calm is a hundredth of a metre a
        // second.
        let turned = wind(std::f32::consts::FRAC_PI_2, 0.5, 0.0, 0.0);
        assert!((turned[0] + 20.005).abs() < 1e-3 && turned[2].abs() < 1e-4, "{turned:?}");
        assert!((length(wind(1.0, 0.0, 0.0, 0.0)) - 0.01).abs() < 1e-6);
        // Sheltered, and thinner higher up.
        assert!((wind(0.0, 1.0, 0.75, 0.0)[2] - 10.0).abs() < 1e-3 && wind(0.0, 1.0, 1.0, 0.0)[2] == 0.0);
        assert!((wind(0.0, 1.0, 0.0, 5000.0)[2] - 40.0 * air(5000.0)).abs() < 1e-3 && wind(0.0, 1.0, 0.0, 50_000.0) == [0.0; 3]);
    }

    #[test]
    fn a_body_is_slowed_by_a_share_of_its_speed() {
        // read_aero.md 1.3: a fifth a second at sea level with `D` 0.2, a
        // tenth of the spin.
        let slow = damping(0.0, 30.0, 0.2, 0.05, 0.0);
        assert!((slow.linear - 0.2).abs() < 1e-6 && slow.angular == 0.1, "{slow:?}");
        assert!((damping(0.0, 30.0, DRAG_WITHOUT_HULL, 0.0, 0.0).linear - 0.4).abs() < 1e-6);
        // Never less than a tenth of the air's thickness; thinner air,
        // less.
        assert!((damping(0.0, 30.0, 0.0, 0.0, 0.0).linear - 0.1).abs() < 1e-6);
        assert!((damping(5000.0, 30.0, 0.2, 0.0, 0.0).linear - 0.2 * air(5000.0)).abs() < 1e-6);
        // The spin: a tenth of the buoyancy damping, or the worker's share
        // above 50 m/s; very fast, the speed goes even where there is no
        // air.
        assert!((damping(0.0, 30.0, 0.4, 0.97, 0.0).angular - 0.1).abs() < 1e-6 && damping(0.0, 30.0, 0.4, 1.5, 0.0).angular == 0.15);
        assert!((damping(0.0, 100.0, 0.2, 0.05, 0.5).angular - 0.5).abs() < 1e-6);
        assert_eq!(damping(50_000.0, 400.0, 0.2, 0.0, 0.0).linear, 0.0);
        assert!((damping(50_000.0, 1000.0, 0.2, 0.0, 0.0).linear - 1.0).abs() < 1e-6 && (damping(50_000.0, 707.2, 0.2, 0.0, 0.0).linear - 0.3335).abs() < 1e-3);
        // As a force: 0.223 of the speed each second, for each kilogram.
        let force = slow.slowing([0.0, 0.0, 50.0], 2000.0);
        assert!((force[2] + 0.223 * 50.0 * 2000.0).abs() < 0.002 * 22_300.0 && force[0] == 0.0, "{force:?}");
    }

    #[test]
    fn one_face_feels_the_air_as_the_note_works_out() {
        // flight.md 2.2: a square metre, leading and lee, at 20, 50 and
        // 100 m/s along z.
        let (ahead, behind, up) = ([0.0, 0.0, 1.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]);
        for (speed, leading, lee) in [(20.0, -2.75, 1.4), (50.0, -124.0, 62.0), (100.0, -926.0, 164.0)] {
            let v = [0.0, 0.0, speed];
            let (front, back) = (face(ahead, 1.0, v, 1.0)[2], face(behind, 1.0, v, 1.0)[2]);
            assert!((front - leading).abs() < 0.03 * leading.abs() && (back - lee).abs() < 0.03 * lee, "{speed}: {front} {back}");
        }
        // Nothing at 15 m/s, and nothing on a face of no size.
        assert_eq!(face(ahead, 1.0, [0.0, 0.0, 15.0], 1.0), [0.0; 3]);
        assert_eq!(face(ahead, 0.0, [0.0, 0.0, 50.0], 1.0), [0.0; 3]);
        // A roof: 306 N/m2 of lift at 50 m/s, 625 from 65 on, with its
        // viscous drag; a floor has the drag alone.
        let roof = face(up, 1.0, [0.0, 0.0, 50.0], 6.0);
        assert!((roof[1] - 306.25).abs() < 0.01 && roof[2] < 0.0 && roof[2] > -0.1, "{roof:?}");
        assert!((face(up, 1.0, [0.0, 0.0, 65.0], 6.0)[1] - 625.0).abs() < 0.01 && (face(up, 1.0, [0.0, 0.0, 300.0], 6.0)[1] - 625.0).abs() < 0.01);
        let floor = face([0.0, -1.0, 0.0], 1.0, [0.0, 0.0, 100.0], 6.0);
        assert!(floor[1] == 0.0 && (floor[2] + 200.0).abs() < 1.0, "{floor:?}");
    }

    /// A box of solid voxels, of 2 x 2 x 6 m.
    fn long_box() -> Hull {
        let mut solid = Vec::new();
        for x in 0..8 {
            for y in 0..8 {
                for z in 0..24 {
                    solid.push(Solid { position: [x, y, z], shape: 0 });
                }
            }
        }
        Hull::of(&[BodyMass { mass: 2000.0, centre: [0.875, 0.875, 2.875], solid, wheels: Vec::new(), reserved: Vec::new(), displaced: None, skin: None, carried: Vec::new(), boxes: Vec::new(), turns: Vec::new() }]).unwrap()
    }

    #[test]
    fn a_hulls_skin_is_its_outer_faces() {
        let (faces, length) = skin(&long_box(), 4);
        assert_eq!(length, 6.0);
        // 2 * (4 + 12 + 12) m2, in pieces of a square metre.
        let area: f32 = faces.iter().map(|f| f.area).sum();
        assert!((area - 56.0).abs() < 1e-3 && faces.len() == 56 && faces.iter().all(|f| (f.area - 1.0).abs() < 1e-5), "{area} {}", faces.len());
        // They look outward, and lie around the centre of mass.
        let top: Vec<&Face> = faces.iter().filter(|f| f.normal == [0.0, FACE_OUTWARD, 0.0]).collect();
        assert!(top.len() == 12 && top.iter().all(|f| (f.at[1] - 1.0).abs() < 1e-5));
        let mut middle = [0.0f32; 3];
        for f in &faces {
            middle = add(middle, scale(f.at, f.area / area));
        }
        assert!(length_of(middle) < 1e-4, "{middle:?}");
        // One piece a side when the blocks are large.
        assert_eq!(skin(&long_box(), 64).0.len(), 6);
    }

    fn length_of(v: V3) -> f32 {
        length(v)
    }

    #[test]
    fn a_box_flying_along_its_length_is_lifted_more_than_it_is_held_back() {
        // flight.md 2.2: 5.6 N / 253 N / 12.6 kN of drag and 75 N / 3.7 kN
        // / 7.5 kN of lift at 20 / 50 / 100 m/s.
        let (faces, length) = skin(&long_box(), 4);
        let flying = |speed: f32, y: f64| BodyFrame::new([0.0, y, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0, 0.0, speed], [0.0; 3], 2000.0);
        for (speed, drag, lift) in [(20.0, 5.6, 75.0), (50.0, 253.0, 3675.0), (100.0, 12_600.0, 7500.0)] {
            let felt = hull(&faces, &flying(speed, 0.0), [0.0; 3], length).unwrap();
            eprintln!("vehicle box of 2 x 2 x 6 m at {speed} m/s: drag {:.1} N, lift {:.1} N, moment {:.2?} N m", -felt.force[2], felt.force[1], felt.torque);
            assert!((-felt.force[2] - drag).abs() < 0.02 * drag && (felt.force[1] - lift).abs() < 0.02 * lift, "{speed}: {felt:?}");
            // Even all round: it is not turned.
            assert!(felt.force[0].abs() < 0.01 && length_of(felt.torque) < 0.01 * lift, "{felt:?}");
        }
        // Nothing below 15 m/s - unless the wind makes up for it - and
        // less in thinner air.
        assert_eq!(hull(&faces, &flying(14.0, 0.0), [0.0; 3], length), None);
        assert!(hull(&faces, &flying(0.0, 0.0), [0.0, 0.0, -50.0], length).is_some_and(|felt| (felt.force[1] - 3675.0).abs() < 75.0));
        let high = hull(&faces, &flying(50.0, 5000.0), [0.0; 3], length).unwrap();
        assert!((high.force[1] - 3675.0 * air(5000.0)).abs() < 40.0);
        assert_eq!(hull(&faces, &flying(50.0, 41_000.0), [0.0; 3], length), None);
        // Turning end over end at rest it feels nothing; with speed, the
        // ends that swing into the air are pushed back.
        let mut tumbling = flying(60.0, 0.0);
        tumbling.spin = [2.0, 0.0, 0.0];
        let felt = hull(&faces, &tumbling, [0.0; 3], length).unwrap();
        assert!(felt.torque[0] < -1.0, "{felt:?}");
        assert_eq!(airspeed(&flying(30.0, 0.0), [0.0, 0.0, -10.0]), 40.0);
    }
}
