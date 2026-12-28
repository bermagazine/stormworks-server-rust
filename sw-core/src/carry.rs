//! What a character's hands do to the things they hold (v1.15.33
//! `sub_14062E720`, run for every character once a scene tick by every
//! process, the host too): a loose object is pulled in front of the
//! character and kept turned as it was taken, and a vehicle's handle is
//! pulled toward the hand (`sub_14062F410`). The keys that turn what is
//! held and the charge of a throw are the entity tick's
//! (`sub_140445A90`), the throw is given when the object is let go
//! (`sub_1404A3A60`).
//!
//! The forces are the original's `event_set_impulse`: one lasts one step.
//! [`capped`] is `sub_140108CB0`, which keeps a force under a limit for
//! each kilogram.

use crate::projectile::normalized;

type V3 = [f32; 3];

/// A 3 x 3 by columns.
type M3 = [f32; 9];

/// Further than this from the character the object is let go (`<= 25.0` of
/// the square, 0x14062E720).
const REACH2: f32 = 25.0;
/// The most a throw is charged with, in ticks.
const FULL_CHARGE: f32 = 125.0;

/// The turn of a character's yaw by columns (`cosf`, `sinf` of `+9200`).
fn yaw_turn(yaw: f32) -> M3 {
    let (c, s) = (yaw.cos(), yaw.sin());
    [c, 0.0, -s, 0.0, 1.0, 0.0, s, 0.0, c]
}

/// `m v`, its sums in the order of `sub_14062E720`.
fn times(m: &M3, v: V3) -> V3 {
    [0, 1, 2].map(|k| (v[1] * m[3 + k] + v[0] * m[k]) + v[2] * m[6 + k])
}

/// `a b` by columns (`sub_1400DABE0`).
fn mul3(a: &M3, b: &M3) -> M3 {
    std::array::from_fn(|k| {
        let (i, j) = (k / 3, k % 3);
        (b[3 * i + 1] * a[3 + j] + b[3 * i] * a[j]) + b[3 * i + 2] * a[6 + j]
    })
}

fn length(v: V3) -> f32 {
    ((v[1] * v[1] + v[0] * v[0]) + v[2] * v[2]).sqrt()
}

/// `sub_140108CB0`: a force of at most `most` for each kilogram.
pub fn capped(force: V3, mass: f32, most: f32) -> V3 {
    let mut a = force.map(|f| f / mass);
    if (a[0] * a[0] + a[1] * a[1]) + a[2] * a[2] > most * most {
        a = normalized(a).map(|v| v * most);
    }
    a.map(|v| v * mass)
}

/// Further than this a hand lets go of a handle (`<= 12.25` of the square,
/// 0x14062F410).
const HANDLE_REACH2: f32 = 12.25;
/// How long ahead both ends of a hand's pull are led by how they move (s).
const LEAD: f32 = 0.40000001;
/// The most a hand pushes a vehicle's body with, for each kilogram.
pub const HANDLE_MOST: f32 = 150.0;

/// How a held thing is turned: its Z and Y axes in the frame of the
/// character's yaw (`+8472..+8480`, `+8484..+8492`). Nought until the
/// character has held an object once; letting go leaves it.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Grip {
    pub ahead: V3,
    pub up: V3,
}

/// The keys that turn what is held (`+9120`).
pub const TURN_LEFT: u64 = 0x800;
pub const TURN_RIGHT: u64 = 0x1000;
pub const TURN_UP: u64 = 0x2000;
pub const TURN_DOWN: u64 = 0x4000;
/// How far a key turns it in a tick (rad).
const TURN: f32 = 0.05;

impl Grip {
    /// As an object of these axes is taken (`sub_1404A0FB0`).
    pub fn of(rows: &[[f64; 3]; 3], yaw: f32) -> Grip {
        let (c, s) = ((-yaw).cos(), (-yaw).sin());
        let local = |a: [f64; 3]| {
            let a = a.map(|v| v as f32);
            [(a[0] * c + a[1] * 0.0) + a[2] * s, (a[0] * 0.0 + a[1]) + a[2] * 0.0, (-s * a[0] + a[1] * 0.0) + a[2] * c]
        };
        Grip { ahead: local(rows[2]), up: local(rows[1]) }
    }

    /// Turned by the keys held down (`sub_140445A90`): about the vertical
    /// and about the character's right, together. It runs, and makes the
    /// axes of length one, with no key too.
    pub fn turn(&mut self, buttons: u64) {
        let of = |less: u64, more: u64| {
            let a = if buttons & less != 0 { -TURN } else { 0.0 };
            if buttons & more != 0 {
                a + TURN
            } else {
                a
            }
        };
        let (a, b) = (of(TURN_LEFT, TURN_RIGHT), of(TURN_DOWN, TURN_UP));
        let m = mul3(&yaw_turn(a), &[1.0, 0.0, 0.0, 0.0, b.cos(), b.sin(), 0.0, -b.sin(), b.cos()]);
        self.ahead = normalized(times(&m, self.ahead));
        self.up = normalized(times(&m, self.up));
    }
}

/// A body as the hands feel it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Held {
    /// The game's rows of its turn, and its centre of mass.
    pub rows: [[f64; 3]; 3],
    pub centre: [f64; 3],
    /// Its velocity and spin as its wrapper keeps them.
    pub velocity: V3,
    pub spin: V3,
    pub mass: f32,
    /// Where it is held, in its own frame from its centre.
    pub point: V3,
}

impl Held {
    /// The held point from the centre, in the world's directions.
    fn lever(&self) -> [f64; 3] {
        let [r0, r1, r2] = self.rows;
        let p = self.point.map(f64::from);
        [0, 1, 2].map(|k| p[1] * r1[k] + p[0] * r0[k] + p[2] * r2[k])
    }

    fn held_at(&self) -> [f64; 3] {
        let l = self.lever();
        [0, 1, 2].map(|k| l[k] + self.centre[k])
    }

    /// How fast the body moves at a point from its centre.
    fn velocity_at(&self, r: V3) -> V3 {
        let (v, w) = (self.velocity, self.spin);
        [(r[2] * w[1] - r[1] * w[2]) + v[0], (r[0] * w[2] - r[2] * w[0]) + v[1], (r[1] * w[0] - r[0] * w[1]) + v[2]]
    }
}

/// The character whose hands they are.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hands {
    /// `+104`, `+1612`.
    pub position: [f64; 3],
    pub velocity: V3,
    /// `+9200`, `+9204`.
    pub yaw: f32,
    pub pitch: f32,
}

/// A force on a body for one step, at a point from its centre.
pub type Push = (V3, V3);

/// What a carried object is given in a tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pull {
    /// The pull toward the place in front of the character.
    pub toward: Push,
    /// The two that keep it turned as it is held; none for a drill rod
    /// (type 163).
    pub turning: Option<[Push; 2]>,
    /// Its spin from now on.
    pub spin: V3,
}

/// The two pushes that turn a body so that its Z and Y are where the hand
/// has them, `strength` for each metre their ends are off, at most `most`
/// for each kilogram.
fn turning(held: &Held, grip: &Grip, turn: &M3, strength: [f32; 3], most: f32) -> [Push; 2] {
    [(held.rows[2], grip.ahead), (held.rows[1], grip.up)].map(|(axis, wanted)| {
        let axis = axis.map(|v| v as f32);
        let wanted = times(turn, wanted);
        let v = held.velocity_at(axis);
        let f = [0, 1, 2].map(|k| ((wanted[k] - axis[k]) - v[k] * 0.1) * strength[k]);
        (capped(f, held.mass, most), axis)
    })
}

/// A carried object's tick (`sub_14062E720`); `charge` how long the throw
/// has been charged (`+9276`), which draws it nearer. None when it is out
/// of reach: it is let go.
pub fn pull(hands: &Hands, held: &Held, grip: &Grip, rod: bool, charge: i32) -> Option<Pull> {
    let at = held.held_at();
    let d = [0, 1, 2].map(|k| at[k] - hands.position[k]);
    if ((d[1] * d[1] + d[0] * d[0]) + d[2] * d[2]) as f32 > REACH2 {
        return None;
    }
    let turn = yaw_turn(hands.yaw);
    let far = 2.2 - (charge as f32).min(FULL_CHARGE) * 0.0099999998;
    let rise = ((hands.pitch - 0.1) * -4.0).max(-0.1).min(4.0);
    let mut along = [0, 1, 2].map(|k| turn[6 + k] * far);
    along[1] += rise;
    let along = normalized(along);
    let off = [0, 1, 2].map(|k| (f64::from(along[k] * far) - d[k]) as f32 - (held.velocity[k] - hands.velocity[k]) * 0.1);
    let l = length(off);
    let n = if l > 0.0 { off.map(|v| v / l) } else { [0.0; 3] };
    let force = n.map(|v| ((v * l.min(0.5)) * held.mass) * 250.0);
    Some(Pull {
        toward: (capped(force, held.mass, 100.0), held.lever().map(|v| v as f32)),
        turning: (!rod).then(|| turning(held, grip, &turn, [held.mass * 10.0; 3], 20.0)),
        spin: held.spin.map(|w| w * 0.98000002),
    })
}

/// A hand's tick on a handle of a vehicle (`sub_14062F410`): the pushes on
/// the body it is on, as clients are told them (event 51), before
/// [`capped`] at [`HANDLE_MOST`]. `held` is the body, `at` the handle's
/// cell in the world, `weight` the body's mass and half that of each soft
/// rope on it, `crouched` the character's `+609`. `steady` is the flag of
/// the request that took it (`+610`, `+611`): the hand is then a metre
/// ahead and pulls from nought to 0.8 m, else at the character and pulls
/// from half a metre to two, and two more pushes keep the body turned as
/// `grip` says. None when it is out of reach: the hand lets go.
pub fn handle(hands: &Hands, crouched: bool, held: &Held, at: [f64; 3], weight: f32, grip: &Grip, steady: bool) -> Option<Vec<Push>> {
    let mut hand = hands.position;
    if crouched {
        hand[1] += -0.4000000059604645;
    }
    let d = [0, 1, 2].map(|k| at[k] - hand[k]);
    if ((d[1] * d[1] + d[0] * d[0]) + d[2] * d[2]) as f32 > HANDLE_REACH2 {
        return None;
    }
    let mut pushes = Vec::with_capacity(3);
    let lever = [0, 1, 2].map(|k| (at[k] - held.centre[k]) as f32);
    let (mut near, mut far) = (0.5f32, 2.0f32);
    if steady {
        (near, far) = (0.0, 0.80000001);
        let (yaw, pitch) = (yaw_turn(hands.yaw), hands.pitch.max(-0.78539819).min(0.78539819));
        let (c, s) = (pitch.cos(), pitch.sin());
        let reach = times(&mul3(&yaw, &[1.0, 0.0, 0.0, 0.0, c, s, 0.0, -s, c]), [0.0, LEAD, 1.0]);
        (0..3).for_each(|k| hand[k] += f64::from(reach[k]));
        let strength = (weight * 0.5 + 0.1).min(100.0);
        // The first four times as strong up and down.
        for (axis, wanted, y) in [(held.rows[2], grip.ahead, 4.0), (held.rows[1], grip.up, 1.0)] {
            let axis = axis.map(|v| v as f32);
            let wanted = times(&yaw, wanted);
            let r = [0, 1, 2].map(|k| lever[k] + axis[k]);
            let v = held.velocity_at(r);
            let f = [0, 1, 2].map(|k| ((wanted[k] - axis[k]) - v[k] * 0.1) * if k == 1 { y } else { 1.0 });
            pushes.push((f.map(|f| strength * f), r));
        }
    }
    let v = held.velocity_at(lever);
    let e = [0, 1, 2].map(|k| ((f64::from(v[k] * LEAD) + at[k]) - (f64::from(hands.velocity[k] * LEAD) + hand[k])) as f32);
    let l = length(e);
    let t = ((l - near) / (far - near)).max(0.0).min(1.0);
    let k = ((weight + 0.1) * 40.0).min(800.0);
    let f = e.map(|e| if l > 0.0 { ((e / l) * (t * t)) * k } else { 0.0 });
    pushes.push(([-(f[0] * 0.25), -(f[1] + f[1]), -(f[2] * 0.25)], lever));
    Some(pushes)
}

/// The push an object let go is thrown with (`sub_1404A3A60`): away from
/// the character, by how far from it the object is and how long the throw
/// was charged; none under eleven ticks.
pub fn throw(position: [f64; 3], held: &Held, charge: i32) -> Option<Push> {
    if charge as u32 <= 10 {
        return None;
    }
    let at = held.held_at();
    let d = [0, 1, 2].map(|k| at[k] - position[k]);
    let l = ((d[0] * d[0] + d[1] * d[1]) + d[2] * d[2]).sqrt() as f32;
    let ticks = f64::from((charge as f32).min(FULL_CHARGE));
    let weight = f64::from((held.mass * 12.0).min(250.0));
    let f = d.map(|v| (ticks * (weight * (f64::from(l) * (v / f64::from(l))))) as f32);
    (f != [0.0; 3] && f.iter().all(|v| v.is_finite())).then(|| (f, held.lever().map(|v| v as f32)))
}

#[cfg(test)]
mod tests {
    use super::*;

    const UPRIGHT: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

    fn someone() -> Hands {
        Hands { position: [10.0, 5.0, -3.0], velocity: [0.0; 3], yaw: 0.7, pitch: 0.1 }
    }

    fn crate_at(centre: [f64; 3]) -> Held {
        Held { rows: UPRIGHT, centre, velocity: [0.0; 3], spin: [0.0; 3], mass: 20.0, point: [0.0; 3] }
    }

    /// Where a level look holds an object: 2.2 m ahead and nearly level.
    fn in_front(h: &Hands) -> [f64; 3] {
        let (s, c) = (h.yaw.sin(), h.yaw.cos());
        [h.position[0] + f64::from(2.2 * s), h.position[1], h.position[2] + f64::from(2.2 * c)]
    }

    #[test]
    fn an_object_in_its_place_is_left_and_one_off_it_is_pulled_there() {
        let h = someone();
        let at = in_front(&h);
        let grip = Grip::of(&UPRIGHT, h.yaw);
        let p = pull(&h, &crate_at(at), &grip, false, 0).unwrap();
        assert!(length(p.toward.0) < 0.01, "{p:?}");
        assert!(p.turning.unwrap().iter().all(|(f, _)| length(*f) < 0.001), "{p:?}");
        // 0.2 m low: up, 250 for each metre and kilogram; the other way
        // when it is high.
        let p = pull(&h, &crate_at([at[0], at[1] - 0.2, at[2]]), &grip, false, 0).unwrap();
        assert!((p.toward.0[1] - 0.2 * 20.0 * 250.0).abs() < 1.0, "{p:?}");
        // Half a metre and more off: at most 100 for each kilogram.
        let p = pull(&h, &crate_at([at[0], at[1] - 1.5, at[2]]), &grip, false, 0).unwrap();
        assert!((length(p.toward.0) - 2000.0).abs() < 0.1, "{p:?}");
        // Charging a throw draws it in, 1.25 m at the most.
        let p = pull(&h, &crate_at(at), &grip, false, 20).unwrap();
        assert!((length(p.toward.0) - 0.2 * 20.0 * 250.0).abs() < 1.0, "{p:?}");
        // A drill rod is not turned; beyond 5 m all are let go.
        assert!(pull(&h, &crate_at(at), &grip, true, 0).unwrap().turning.is_none());
        assert!(pull(&h, &crate_at([10.0, 5.0, 2.01]), &grip, false, 0).is_none());
        assert!(pull(&h, &crate_at([10.0, 5.0, 1.99]), &grip, false, 0).is_some());
    }

    #[test]
    fn looking_up_lifts_it_and_looking_down_lowers_it_little() {
        let mut h = someone();
        let up = |h: &Hands| pull(h, &crate_at(h.position), &Grip::default(), true, 0).unwrap().toward.0[1];
        h.pitch = -1.0;
        assert!(up(&h) > 1000.0);
        h.pitch = 1.0;
        assert!(up(&h) < 0.0 && up(&h) > -200.0, "{}", up(&h));
    }

    /// The character turned by a right angle since: the object is turned
    /// after it, its Z pushed to where the character's right was.
    #[test]
    fn it_turns_with_the_character_and_with_the_keys() {
        let mut h = Hands { yaw: 0.0, ..someone() };
        let mut grip = Grip::of(&UPRIGHT, h.yaw);
        assert_eq!((grip.ahead, grip.up), ([0.0, 0.0, 1.0], [0.0, 1.0, 0.0]));
        h.yaw = std::f32::consts::FRAC_PI_2;
        let p = pull(&h, &crate_at(h.position), &grip, false, 0).unwrap();
        let [(f, at), (g, _)] = p.turning.unwrap();
        assert_eq!(at, [0.0, 0.0, 1.0]);
        assert!((f[0] - 200.0).abs() < 0.1 && (f[2] + 200.0).abs() < 0.1, "{f:?}");
        assert!(length(g) < 0.001, "{g:?}");
        // One key for a tick: 0.05 rad about the vertical; both undo each
        // other.
        grip.turn(TURN_RIGHT);
        assert!((grip.ahead[0] - 0.05f32.sin()).abs() < 1e-6 && (grip.up[1] - 1.0).abs() < 1e-6, "{grip:?}");
        grip.turn(TURN_LEFT);
        grip.turn(TURN_LEFT | TURN_RIGHT | TURN_UP | TURN_DOWN);
        assert!((grip.ahead[2] - 1.0).abs() < 1e-6, "{grip:?}");
        grip.turn(TURN_UP);
        assert!((grip.ahead[1] + 0.05f32.sin()).abs() < 1e-6, "{grip:?}");
    }

    /// A cart of 100 kg: from half a metre the hand pulls it, harder the
    /// further it is, 800 at the most, a quarter of it sideways and twice
    /// up; past 3.5 m it lets go.
    #[test]
    fn a_hand_pulls_the_handle_it_holds() {
        let h = someone();
        let grip = Grip::default();
        let cart = Held { mass: 100.0, ..crate_at([h.position[0] + 3.0, h.position[1], h.position[2]]) };
        let push = |d: [f64; 3]| {
            let at = [0, 1, 2].map(|k| h.position[k] + d[k]);
            handle(&h, false, &cart, at, 100.0, &grip, false).map(|p| {
                assert_eq!(p.len(), 1);
                assert_eq!(p[0].1, [0, 1, 2].map(|k| (at[k] - cart.centre[k]) as f32));
                p[0].0
            })
        };
        assert_eq!(push([0.4, 0.0, 0.0]).unwrap().map(f32::abs), [0.0; 3]);
        assert!((push([1.25, 0.0, 0.0]).unwrap()[0] + 0.25 * 800.0 * 0.25).abs() < 0.01);
        assert!((push([3.0, 0.0, 0.0]).unwrap()[0] + 200.0).abs() < 0.01);
        assert!((push([0.0, -3.0, 0.0]).unwrap()[1] - 1600.0).abs() < 0.01);
        assert!(push([3.49, 0.0, 0.0]).is_some() && push([3.51, 0.0, 0.0]).is_none());
        // A light one: 40 for each kilogram; the ropes on it count.
        let light = handle(&h, false, &cart, [h.position[0] + 3.0, 5.0, -3.0], 1.0, &grip, false).unwrap();
        assert!((light[0].0[0] + 1.1 * 40.0 * 0.25).abs() < 0.001);
        // Crouched the hand is 0.4 m lower.
        let low = handle(&h, true, &cart, [h.position[0], h.position[1] - 0.4, h.position[2]], 100.0, &grip, false).unwrap();
        assert_eq!(low[0].0.map(f32::abs), [0.0; 3]);
    }

    /// Held steady: the hand is a metre ahead and 0.4 m up, pulls at once,
    /// and the body is turned to the grip.
    #[test]
    fn a_handle_held_steady_is_kept_in_front_and_turned() {
        let h = Hands { yaw: 0.0, pitch: 0.0, ..someone() };
        let ahead = [h.position[0], h.position[1] + f64::from(0.40000001f32), h.position[2] + 1.0];
        let body = Held { mass: 100.0, ..crate_at(ahead) };
        let grip = Grip::of(&UPRIGHT, 0.0);
        let still = handle(&h, false, &body, ahead, 100.0, &grip, true).unwrap();
        assert_eq!(still.len(), 3);
        assert!(still.iter().all(|(f, _)| length(*f) < 0.01), "{still:?}");
        assert_eq!((still[0].1, still[1].1, still[2].1), ([0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [0.0; 3]));
        // Turned to look the other way: its Z is pushed over by 50.1 for
        // each metre, up and down four times that.
        let turned = Grip { ahead: [1.0, 0.5, 0.0], ..grip };
        let (f, _) = handle(&h, false, &body, ahead, 100.0, &turned, true).unwrap()[0];
        assert!((f[0] - 50.1).abs() < 0.01 && (f[1] - 0.5 * 4.0 * 50.1).abs() < 0.01 && (f[2] + 50.1).abs() < 0.01, "{f:?}");
    }

    #[test]
    fn a_throw_goes_away_from_the_character_by_its_charge() {
        let h = someone();
        let held = crate_at([h.position[0], h.position[1], h.position[2] + 2.0]);
        assert!(throw(h.position, &held, 10).is_none());
        // 20 kg: 240 for each metre and tick.
        let (f, at) = throw(h.position, &held, 11).unwrap();
        assert_eq!((f, at), ([0.0, 0.0, 11.0 * 240.0 * 2.0], [0.0; 3]));
        // At most 125 ticks and 250 for each metre.
        let heavy = Held { mass: 400.0, ..held };
        assert_eq!(throw(h.position, &heavy, 600).unwrap().0, [0.0, 0.0, 125.0 * 250.0 * 2.0]);
    }
}
