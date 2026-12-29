//! A vehicle's moving parts in the world (`sw_core::logic::moving`): the
//! balls of its older wheels and the leaves of its doors, each a rigid
//! body of its own on a hinge or slider to the vehicle's piece it hangs
//! on, the ropes of its winches between two pieces, and the blades of its
//! rotors (`sw_core::flight::rotor::RotorBlades`) on a hinge about the
//! rotor's axis.
//!
//! A rotor's blades are one dynamic body of boxes, as the original makes
//! it (`sub_1402505D0`): in collision group 8 with the mask 119 - so it
//! meets the ground and every vehicle, its own vehicle's other bodies
//! included, but no other rotor - and kept off the body it hangs on by
//! its hinge (`sub_1400F71D0`, `disableCollisionsBetweenLinkedBodies`).
//! It is an "extra mass" of the mass-ratio rule of 10 kg (`sub_1402513A0`
//! writes 10.0 into `comp+664`; `read_aero.md` 4.4): `s max(10, M / 120)`
//! with a gravity that keeps its weight at 100 N
//! (`sw_core::joint::extra_weight`). It has no damping, Bullet's inertia
//! of the box around its blades ([`RotorBlades::inertia`]), and Rapier's
//! gyroscopic term (on for every dynamic body; explicit and keeping the
//! spin's momentum, where Bullet's flag 8 integrates it implicitly). Its
//! hinge's motor turns it at [`RotorBlades::speed`] radians a second
//! (made slower with a larger inertia where the library cannot turn a body
//! that fast, `spin_share`) with up to [`BLADE_MOTOR_IMPULSE`] a step, and
//! only while the part is on a torque island (`sub_140252E50` -> `sub_1400F9600`, enable `comp+472 !=
//! 0`). Water propellers without the flag `0x80000` have such a body too.
//!
//! After every tick of the vehicle's logic in which they ticked, their
//! joints are told what the parts' ticks made of their inputs; after every
//! step of the world in which the vehicle moved, the parts read back where
//! their joints stand.
//!
//! Clients are told nothing of them beyond what they were told before:
//! none of these classes has an element in message 18 (the entry at +816
//! of their tables is the common one, which says no: read in IDA for this,
//! see `sw_core::logic::moving`), so the event keeps one element per body
//! plus the ray-cast wheels; and the records of event 47 for wheels and
//! doors are not sent, as before.

use sw_core::door::{self, LEAF_MASS};
use sw_core::drive::{disc, ski};
use sw_core::drive::train::Train;
use sw_core::flight::rotor::{RotorBlades, BLADE_HALF_CHORD, BLADE_HALF_THICKNESS, BLADE_MOTOR_IMPULSE};
use sw_core::logic::moving::Moving;
use sw_core::drive::wheel::{self, WheelParams};
use sw_core::space::{BodyId, Ghost, JointId, JointSpec, Part, RopeId, Shape, Space, Wake, WHEEL_BALL_GROUPS};

use super::Piece;
use crate::sensing::SonarBody;
use crate::streamer::{PartKind, RopeNode};

/// How much of its spin a leaf loses a second.
const LEAF_SPIN_LOSS: f64 = 0.1;
/// A leaf's friction against what it meets.
const LEAF_FRICTION: f64 = 0.8;

/// What of a vehicle's moving parts is in the world, in the order of the
/// lists of [`Moving`]: `None` for a part that is not (one whose piece the
/// world does not have, a winch whose two halves are one piece).
#[derive(Debug, Default)]
pub(super) struct Placed {
    discs: Vec<Option<(BodyId, JointId)>>,
    doors: Vec<Option<(BodyId, JointId)>>,
    ropes: Vec<Option<RopeId>>,
    rotors: Vec<Option<(BodyId, JointId)>>,
    propellers: Vec<Option<(BodyId, JointId)>>,
    /// The balls of the ray-cast wheels, in the order of the drive's
    /// wheels: under Bullet only (`balls`).
    balls: Vec<Option<(BodyId, JointId)>>,
    /// Each ball's pose as the world left it after the step before the last
    /// (`copy_ball_poses`, after every step): what the original's message 18
    /// tells of the wheel (`read_wheels.md` 1.4).
    ball_poses: Vec<Option<([f64; 3], [f32; 4])>>,
    /// Of each class-4 wheel (in the order of `discs`): its ghost (under
    /// Bullet), what its tyre holds on to, and its brake as its step C
    /// left it in the tick before (`comp+536`, which step B reads before
    /// this tick's step C writes it).
    ghosts: Vec<Option<Ghost>>,
    holds: Vec<Vec<disc::Hold>>,
    braked: Vec<bool>,
    /// Of each ski (in the order of `Moving::skis`): its body, its hinge
    /// and the hinge's origin on the piece; its ghost (under Bullet); what
    /// step B keeps of the things it touches (`+744`); what its activate
    /// threshold holds (`+800`).
    skis: Vec<Option<(BodyId, JointId, [f64; 3])>>,
    ski_ghosts: Vec<Option<Ghost>>,
    ski_records: Vec<Vec<ski::Record>>,
    ski_held: Vec<f32>,
    /// Of each pressure plate (`Moving::plates`): its sphere and slider.
    plates: Vec<Option<(BodyId, JointId)>>,
    /// The parts whose physics object carries a copy of its body's owner
    /// record (`obj+192`, type 1 with the vehicle and the body, `+16` the
    /// component): the class-41 wheel's ball (`sub_1402BC300` 0x1402BC5F4),
    /// a door's leaf (`sub_1402E9CF0`, `sub_1402EB880`), a class-4 wheel's
    /// disc (`sub_14030C610` of v1.15.33), a ski (`sub_1403878A0`) and a
    /// pressure plate's sphere (`sub_14032AEF0`). A round or a
    /// blast that meets one hits that body (`sub_1404A0A70` /
    /// `sub_1404A1E80` case 1): an event 53 and a push on the body for
    /// each such object a blast overlaps.
    owned: Vec<(BodyId, u32)>,
}

/// Bullet's collision group of a rotor's blades and what it meets
/// (`sub_1402505D0` on the host: `sub_1400F6450(.., 8, 119, ..)`).
const BLADE_GROUPS: (u32, u32) = (8, 119);

/// The friction of a rotor's blades: Bullet's construction default, 0.5
/// (`xmmword_1409AE760`, the `m_friction` the create handler
/// `sub_1400EC950` gives every compound body). Nothing sets another on the
/// blades' body - `sub_1402505D0` and the physics build `sub_14024FE90`
/// never call `set_friction` (`sub_1400F7960`), which only the vehicle's
/// own bodies get (0.8, `sub_1403B9B70`).
pub(super) const BLADE_FRICTION: f64 = 0.5;

/// [`BLADE_FRICTION`]; in tests `SW_BLADE_FRICTION=x` gives another, for
/// comparisons with the former (`NaN`: the vehicle's 0.8) in one build.
fn blade_friction() -> f64 {
    #[cfg(test)]
    if let Some(f) = std::env::var("SW_BLADE_FRICTION").ok().and_then(|v| v.parse().ok()) {
        return f;
    }
    BLADE_FRICTION
}

#[cfg(test)]
impl Placed {
    /// A vehicle's parts of one door leaf and one rotor's blades.
    pub(super) fn with_door_and_rotor(door: (BodyId, JointId), rotor: (BodyId, JointId)) -> Placed {
        Placed { doors: vec![Some(door)], rotors: vec![Some(rotor)], ..Placed::default() }
    }
}

impl Placed {
    /// The leaf of a door, by its place among the logic's doors.
    pub(super) fn door_leaf(&self, door: usize) -> Option<BodyId> {
        self.doors.get(door).copied().flatten().map(|(leaf, _)| leaf)
    }

    fn list(&self, kind: PartKind) -> &[Option<(BodyId, JointId)>] {
        match kind {
            PartKind::Disc => &self.discs,
            PartKind::Ball => &self.balls,
            PartKind::Door => &self.doors,
            PartKind::Ski | PartKind::Bogie => &[],
        }
    }

    /// The body of a part that writes one into the state file, by its
    /// place in the list of its kind.
    pub(super) fn body(&self, kind: PartKind, index: usize) -> Option<BodyId> {
        if kind == PartKind::Ski {
            return self.skis.get(index).copied().flatten().map(|(body, _, _)| body);
        }
        self.list(kind).get(index).copied().flatten().map(|(body, _)| body)
    }

    /// Every one of them.
    pub(super) fn kept_bodies(&self) -> impl Iterator<Item = (PartKind, u32, BodyId)> + '_ {
        PartKind::ALL.into_iter().flat_map(move |kind| {
            let count = if kind == PartKind::Ski { self.skis.len() } else { self.list(kind).len() };
            (0..count).filter_map(move |i| Some((kind, i as u32, self.body(kind, i)?)))
        })
    }

    /// The nodes of the winches' ropes, by the winches' places.
    pub(super) fn kept_ropes(&self, space: &Space) -> Vec<(u32, Vec<RopeNode>)> {
        let nodes = |rope: RopeId| space.soft_rope_motion(rope).into_iter().map(|[x, y, z, u, v, w]| ([x, y, z], [u, v, w].map(|v| v as f32))).collect::<Vec<_>>();
        self.ropes.iter().enumerate().filter_map(|(i, made)| Some((i as u32, nodes((*made)?)))).filter(|(_, nodes)| !nodes.is_empty()).collect()
    }

    /// Whether a tick of the drive moves, after the vehicle's logic, a
    /// class-41 wheel's ball ([`move_balls`]) that another vehicle's tick
    /// can meet in the world.
    pub(super) fn has_balls(&self) -> bool {
        self.balls.iter().any(Option::is_some)
    }

    /// The same of class-4 wheels' and skis' ghosts ([`slip`], [`skis`]).
    pub(super) fn has_ghosts(&self) -> bool {
        self.ghosts.iter().any(Option::is_some) || self.ski_ghosts.iter().any(Option::is_some)
    }

    pub(super) fn is_empty(&self) -> bool {
        self.discs.is_empty() && self.doors.is_empty() && self.ropes.is_empty() && self.rotors.is_empty() && self.propellers.is_empty() && self.balls.is_empty() && self.skis.is_empty() && self.plates.is_empty()
    }

    /// The document body whose owner record a part's object carries
    /// ([`Placed::owned`]).
    pub(super) fn owner_of(&self, id: BodyId) -> Option<u32> {
        self.owned.iter().find(|(b, _)| *b == id).map(|(_, body)| *body)
    }

    /// The document body of the component a part's owner record names
    /// (`obj+192`'s `+16`, v1.15.33): the copies of a class-41 wheel's ball
    /// (`sub_140310970`), a door's leaf (`sub_14033DF80`, `sub_14033FA90`),
    /// a pressure plate's sphere (`sub_14032AEF0`) and a rotor's or a
    /// propeller's blades (`sub_1402A4A30`, `sub_1402BC270`) do. A class-4
    /// wheel's ball (`sub_14030C610`) and a ski (`sub_1403878A0`) carry the
    /// body's own record, which names none.
    pub(super) fn component_body(&self, id: BodyId, drive: &Train) -> Option<u32> {
        let at = |list: &[Option<(BodyId, JointId)>]| list.iter().position(|made| made.is_some_and(|(b, _)| b == id));
        if at(&self.discs).is_some() || self.skis.iter().flatten().any(|(b, _, _)| *b == id) {
            return None;
        }
        self.owner_of(id)
            .or_else(|| at(&self.rotors).and_then(|i| drive.rotors.get(i)).map(|r| r.body))
            .or_else(|| at(&self.propellers).and_then(|i| drive.propellers.get(i)).map(|p| p.body))
    }

    /// The parts' bodies whose owner record is of kind 1, a vehicle's, as
    /// its body's: a radar takes them for candidates (`sub_140722490`).
    /// A disc's (`sub_1402B7DB0`) and a ski's (`sub_140333870`) object
    /// carries the body's own record; a wheel's ball (`sub_1402BC300`), a
    /// door's leaf (`sub_1402E9CF0`) and a pressure plate's sphere
    /// (`sub_1402D6BC0`) a copy of it. The rotors' (`sub_1402505D0`) and
    /// propellers' (`sub_1402679D0`) blades carry a copy turned to kind 5,
    /// which a radar does not take but whose vehicle id its rays read.
    pub(super) fn vehicle_kind_bodies(&self) -> impl Iterator<Item = BodyId> + '_ {
        let parts = self.discs.iter().chain(&self.doors).chain(&self.balls).flatten().map(|(body, _)| *body);
        parts.chain(self.skis.iter().flatten().map(|(body, _, _)| *body)).chain(self.plates.iter().flatten().map(|(body, _)| *body))
    }

    /// The parts' bodies as a sonar's ping meets them
    /// ([`crate::sensing::Board::sonar_bodies`]): a door's leaf is a box, a
    /// ski and a rotor's blades compounds, the wheels and the plates
    /// spheres.
    pub(super) fn sonar_bodies(&self, vehicle: u32, lists: &mut [Vec<SonarBody>; 6]) {
        use crate::sensing::{BOXES, COMPOUNDS, SPHERES};
        let of = |made: &Option<(BodyId, JointId)>| made.as_ref().map(|(body, _)| SonarBody::Of(vehicle, *body));
        lists[BOXES].extend(self.doors.iter().filter_map(of));
        lists[COMPOUNDS].extend(self.skis.iter().flatten().map(|(body, _, _)| SonarBody::Of(vehicle, *body)));
        lists[COMPOUNDS].extend(self.rotors.iter().chain(&self.propellers).flatten().map(|(body, _)| SonarBody::Other(*body)));
        lists[SPHERES].extend(self.discs.iter().chain(&self.balls).chain(&self.plates).filter_map(of));
    }

    /// The rigid bodies of the parts.
    pub(super) fn bodies(&self) -> impl Iterator<Item = BodyId> + '_ {
        let parts = self.discs.iter().chain(&self.doors).chain(&self.rotors).chain(&self.propellers).chain(&self.balls).flatten().map(|(body, _)| *body);
        parts.chain(self.skis.iter().flatten().map(|(body, _, _)| *body)).chain(self.plates.iter().flatten().map(|(body, _)| *body))
    }

    /// The hinge of each class-4 wheel's ball (for prints).
    #[cfg(test)]
    pub(super) fn disc_joints(&self) -> impl Iterator<Item = Option<JointId>> + '_ {
        self.discs.iter().map(|d| d.map(|(_, j)| j))
    }

    /// What message 18 tells of each class-41 wheel, in drive order: its
    /// ball's pose copied after the step before (`comp+328`, which
    /// `sub_1402BCF00` fills in the bodies' update `sub_1404F67E0` - run in
    /// the scene tick `sub_1405BF0C0` after the read-back `sub_1400F44D0` and
    /// after message 18 `sub_1405C5F20` is built, 0x1405C0249 / 0x1405C0254 /
    /// 0x1405C027D, and the same in the synchronous path 0x1405C31E3 /
    /// 0x1405C31F2 / 0x1405C321A), while the bodies are told as this step
    /// left them (`sub_1405C5F20` reads `body+1816`'s `obj+24`). A ball not
    /// yet copied is told where it is.
    pub(super) fn wheel_ball_poses(&self, space: &Space) -> Vec<Option<([f64; 3], [f32; 4])>> {
        self.balls
            .iter()
            .enumerate()
            .map(|(index, made)| {
                let (ball, _) = made.as_ref()?;
                self.ball_poses.get(index).copied().flatten().or_else(|| space.frame(*ball).map(|f| (f.centre, f.rotation)))
            })
            .collect()
    }

    /// After a step and the message 18 built from it: each ball's pose as
    /// the step left it, for the next tick's event (`sub_1404F67E0` ->
    /// `sub_1403CEF50` -> `sub_1403AF550` -> vt+800 `sub_1402BCF00`, every
    /// tick for every vehicle).
    pub(super) fn copy_ball_poses(&mut self, space: &Space) {
        self.ball_poses = self.balls.iter().map(|made| made.as_ref().and_then(|(ball, _)| space.frame(*ball)).map(|f| (f.centre, f.rotation))).collect();
    }

    /// The blade bodies, their source class (rotor or water propeller), and
    /// their index in that class's drive list.
    pub(super) fn blade_bodies(&self) -> impl Iterator<Item = (bool, usize, BodyId)> + '_ {
        let rotors = self.rotors.iter().enumerate().filter_map(|(index, made)| made.as_ref().map(|(body, _)| (true, index, *body)));
        let propellers = self.propellers.iter().enumerate().filter_map(|(index, made)| made.as_ref().map(|(body, _)| (false, index, *body)));
        rotors.chain(propellers)
    }
}

/// Whether a vehicle has parts to put in: moving parts, rotors or
/// propellers with blades, or - under Bullet - ray-cast wheels' balls.
pub(super) fn any(moving: &Moving, drive: &Train, bullet: bool) -> bool {
    !moving.is_empty() || drive.rotors.iter().any(|r| r.blades.is_some()) || drive.propellers.iter().any(|p| p.blades.is_some()) || (bullet && !drive.wheels.is_empty())
}

/// How much slower than the original the blades' body is turned, and how
/// much more inertia it has about its axis for it: the library holds every
/// body under a quarter turn a step (`MAX_ROTATION` of its solver, 47.1
/// rad/s at 60 steps a second), and a hinge's motor asked for more turns
/// the vehicle the other way to make it up - an `aircraft_propeller`
/// (`force_emitter_rotation_speed` 3) wants 58 rad/s at 19.3 turns a
/// second of its island. Turned `rotation_speed` times slower with that
/// many times the inertia about the axis, the blades keep the original's
/// angular momentum, so its spin-up kick, its gyroscopic couple and its
/// weight are the original's; only how fast a blade's edge moves when it
/// strikes something is not. Bullet has no such cap: under Bullet the
/// blades turn as fast as the original's, with Bullet's own inertia of
/// the compound (`sw_core::space::parts` tests show the cap).
fn spin_share(b: &RotorBlades, bullet: bool) -> f32 {
    if bullet {
        1.0
    } else {
        b.rotation_speed.max(1.0)
    }
}

/// Makes the exact subset of a class-2 blade compound that is active, as
/// `sub_1402505D0` does: the body is made with its middle at the hub, its
/// blades about that middle shifted by [`RotorBlades::active_centroid`],
/// and only the hinge's second frame knows of the shift. So the hinge
/// starts apart by it - most of `force_emitter_blade_height` - and pulls
/// blades and vehicle together in the first steps: a light craft drops by
/// some centimetres as it is spawned. The body's own frame is the part's,
/// not the vehicle's, as in the original (the pose is vehicle x part x
/// `RotY(angle)`): its first sub-step takes the inertia as if it was not
/// turned (`add_body` in the Bullet shim), so the frame shows. `turn` is
/// the current hinge rotation relative to the parent piece. Returns the
/// part and the axes to place it at in its piece.
fn active_blades_part(
    b: &RotorBlades,
    on_centre: [f64; 3],
    (mass, gravity): (f64, f64),
    active: u32,
    turn: [[f64; 3]; 3],
    bullet: bool,
) -> Option<(Part, [[f64; 3]; 3])> {
    let local = b.active_centroid(active)?;
    let axis = f64s(b.axis);
    let x = f64s(b.x);
    let z = f64s(b.z);
    let centre = [0, 1, 2].map(|i| x[i] * f64::from(local[0]) + axis[i] * f64::from(local[1]) + z[i] * f64::from(local[2]));
    let up = axis.map(|v| v * f64::from(b.height));
    // The body's frame, and a direction of the vehicle's in it.
    let own = [x, axis, cross(x, axis)];
    let inward = |v: [f64; 3]| own.map(|column| column[0] * v[0] + column[1] * v[1] + column[2] * v[2]);
    let boxes = b
        .blades()
        .enumerate()
        .filter(|(index, _)| *index < 32 && active & (1u32 << *index) != 0)
        .map(|(_, (at, out))| {
            let half = [f64::from(b.length) * 0.5, f64::from(BLADE_HALF_THICKNESS), f64::from(BLADE_HALF_CHORD)];
            (inward(less(add(f64s(at), up), centre)), half, blade_axes(f64s(out), axis).map(inward))
        })
        .collect();
    let identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let inertia = if b.count <= 32 && active == blade_mask(b.count) {
        // Keep the former full-set inertia path, including the Rapier spin
        // compensation. Bullet ignores Part.inertia for compounds and asks
        // its shape to calculate inertia after all active children are added.
        let mut moments = f64s(b.inertia(mass as f32));
        moments[1] *= f64::from(spin_share(b, bullet));
        Some(([0.0; 3], moments, identity))
    } else {
        // Partial-set inertia is open for Rapier: the original Bullet source
        // proves a compound AABB calculation (`sub_1400EC950`), but the
        // executable's child-box margin is unknown. Leave this unset rather
        // than pass off a guessed margin/AABB as exact. Bullet still derives
        // its own inertia from this active-only compound.
        None
    };
    let frame = [x, cross(axis, x), axis];
    let hub = f64s(b.hub);
    let part = Part {
        centre: less(hub, on_centre),
        shape: Shape::Boxes(boxes),
        mass,
        inertia,
        gravity,
        friction: blade_friction(),
        spin_loss: 0.0,
        joint: JointSpec {
            slider: false,
            origins: [less(hub, on_centre), inward(centre).map(|v| -v)],
            // Keep the second frame in the unspun rotor basis. The body is
            // placed at `turn`, so the hinge starts at its previous angle.
            axes: [frame, frame.map(inward)],
            limits: None,
        },
        groups: Some(BLADE_GROUPS),
    };
    let placed = own.map(|v| [0, 1, 2].map(|i| turn[0][i] * v[0] + turn[1][i] * v[1] + turn[2][i] * v[2]));
    Some((part, placed))
}

/// The axes of a blade's box (`RotY(a)` of `sub_1402505D0`): along the
/// blade, along the rotor's axis, and their cross product, so that they are
/// a rotation. With `axis x out` they were a reflection, which a box's
/// rotation cannot be: the quaternion taken from them laid the boxes
/// askew, and Bullet's inertia of the compound (the box of its AABB) came
/// out 5.5 / 8.8 / 11.7 kg m2 for the test plane's propeller instead of
/// 7.5 / 7.5 / 15, the airframe rolling 0.82 times as far as the
/// original's at the spin-up (`read_aero.md` 4.10).
fn blade_axes(out: [f64; 3], axis: [f64; 3]) -> [[f64; 3]; 3] {
    [out, axis, cross(out, axis)]
}

/// A right-handed turn about the class-2 part's local axis, as the hinge's
/// saved angle makes the rebuilt body's initial pose (`sub_1402505D0`).
fn rotor_turn(axis: [f64; 3], angle: f64) -> [[f64; 3]; 3] {
    let length = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
    let [x, y, z] = axis.map(|v| v / length);
    let (sin, cos) = (angle as f32).sin_cos();
    let (sin, cos) = (f64::from(sin), f64::from(cos));
    let t = 1.0 - cos;
    [
        [cos + x * x * t, x * y * t + z * sin, x * z * t - y * sin],
        [x * y * t - z * sin, cos + y * y * t, y * z * t + x * sin],
        [x * z * t + y * sin, y * z * t - x * sin, cos + z * z * t],
    ]
}

fn blade_mask(count: u32) -> u32 {
    match count.min(32) {
        0 => 0,
        32 => u32::MAX,
        n => (1u32 << n) - 1,
    }
}

/// After class 2 changes `active_rotors` or repairs a blade, discard the
/// former compound and hinge and make a body from the remaining boxes.
/// The original rebuilds at the saved hinge angle and makes no body when
/// every blade is gone (`sub_1402505D0`).
pub(super) fn rebuild_blades(
    space: &mut Space,
    placed: &mut Placed,
    pieces: &[Piece],
    piece_of: &[usize],
    drive: &mut Train,
    weights: &crate::vehicle::Weights,
    bullet: bool,
) -> bool {
    if !crate::physics::FIT_BLADE_BODIES.load(std::sync::atomic::Ordering::Relaxed) {
        return false;
    }
    let piece = |body: u32| piece_of.get(body as usize).and_then(|p| pieces.get(*p));
    let weight = |list: &[Option<(f64, f64)>], index: usize| list.get(index).copied().flatten().unwrap_or((sw_core::joint::BLADE_MASS, 1.0));
    let mut rebuilt = false;
    for (index, rotor) in drive.rotors.iter_mut().enumerate() {
        if !rotor.blade_state.rebuild {
            continue;
        }
        let Some(slot) = placed.rotors.get_mut(index) else { continue };
        let old = slot.take();
        let angle = old.as_ref().and_then(|(_, joint)| space.joint_position(*joint)).unwrap_or(0.0) as f32 as f64;
        if let Some((body, joint)) = old {
            space.remove_joint(joint);
            space.remove(body);
        }
        let made = rotor.blades.as_ref().and_then(|b| {
            let active = rotor.blade_state.active_rotors & blade_mask(b.count);
            let turn = rotor_turn(f64s(b.axis), angle);
            let on = piece(rotor.body)?;
            let (part, axes) = active_blades_part(b, on.centre, weight(&weights.blades, index), active, turn, bullet)?;
            space.add_part_with_rotation(on.id, &part, axes)
        });
        *slot = made;
        rotor.blade_state.rebuild = false;
        rebuilt = true;
    }
    for (index, propeller) in drive.propellers.iter_mut().enumerate() {
        if !propeller.blade_state.rebuild {
            continue;
        }
        let Some(slot) = placed.propellers.get_mut(index) else { continue };
        let old = slot.take();
        let angle = old.as_ref().and_then(|(_, joint)| space.joint_position(*joint)).unwrap_or(0.0) as f32 as f64;
        if let Some((body, joint)) = old {
            space.remove_joint(joint);
            space.remove(body);
        }
        let made = propeller.blades.as_ref().and_then(|b| {
            let active = propeller.blade_state.active_rotors & blade_mask(b.count);
            let turn = rotor_turn(f64s(b.axis), angle);
            let on = piece(propeller.body)?;
            let (part, axes) = active_blades_part(b, on.centre, weight(&weights.propeller_blades, index), active, turn, bullet)?;
            space.add_part_with_rotation(on.id, &part, axes)
        });
        *slot = made;
        propeller.blade_state.rebuild = false;
        rebuilt = true;
    }
    rebuilt
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn f64s(v: [f32; 3]) -> [f64; 3] {
    v.map(f64::from)
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn less(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// Puts a vehicle's moving parts in, on its pieces as just put in:
/// `piece_of` says for each body of its document its piece, `ropes` are
/// the winches the vehicle's assembly has between pieces (the place of
/// their pair, and the two pieces).
pub(super) fn place(space: &mut Space, pieces: &[Piece], piece_of: &[usize], moving: &Moving, ropes: &[(usize, [usize; 2])], drive: &Train, weights: &crate::vehicle::Weights) -> Placed {
    let mut placed = Placed::default();
    if !any(moving, drive, space.is_bullet()) {
        return placed;
    }
    let piece = |body: u32| piece_of.get(body as usize).and_then(|p| pieces.get(*p));
    let heaviest = pieces.iter().map(|p| p.mass).fold(0.0, f64::max);
    let blades = super::FIT_BLADE_BODIES.load(std::sync::atomic::Ordering::Relaxed);
    let bullet = space.is_bullet();
    // What the mass-ratio rule made of them (`crate::vehicle::Weights`);
    // 10 kg weighing 100 N when it was not worked out.
    let blade_weight = |w: Option<&Option<(f64, f64)>>| w.copied().flatten().unwrap_or((sw_core::joint::BLADE_MASS, 1.0));
    let identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for (index, r) in drive.rotors.iter().enumerate().filter(|_| blades) {
        let weight = blade_weight(weights.blades.get(index));
        let made = r.blades.as_ref().and_then(|b| {
            let on = piece(r.body)?;
            let active = r.blade_state.active_rotors & blade_mask(b.count);
            let (part, axes) = active_blades_part(b, on.centre, weight, active, identity, bullet)?;
            space.add_part_with_rotation(on.id, &part, axes)
        });
        placed.rotors.push(made);
    }
    for (index, p) in drive.propellers.iter().enumerate().filter(|_| blades) {
        let weight = blade_weight(weights.propeller_blades.get(index));
        let made = p.blades.as_ref().and_then(|b| {
            let on = piece(p.body)?;
            let active = p.blade_state.active_rotors & blade_mask(b.count);
            let (part, axes) = active_blades_part(b, on.centre, weight, active, identity, bullet)?;
            space.add_part_with_rotation(on.id, &part, axes)
        });
        placed.propellers.push(made);
    }
    if bullet {
        for w in &drive.wheels {
            let axes = [0, 1, 2].map(|axis| [0, 1, 2].map(|i| f64::from(w.params.rest[3 * axis + i])));
            let part = piece(w.body).map(|on| ball_part(&w.params, on));
            let made = piece(w.body).zip(part.as_ref()).and_then(|(on, part)| space.add_part_with_rotation(on.id, part, axes));
            if let Some((ball, _)) = made {
                placed.owned.push((ball, w.body));
            }
            placed.balls.push(made);
        }
    }
    for (index, d) in moving.discs.iter().enumerate() {
        let made = piece(d.body).and_then(|on| {
            let p = &d.params;
            let hub = less(f64s(p.hub), on.centre);
            let axes = p.axes.map(f64s);
            // An extra mass of the mass-ratio rule, with a floor of its own
            // (`sw_core::drive::disc::MASS_FLOOR`).
            let raw = f64::from(p.mass.max(crate::vehicle::DISC_MASS_LEAST));
            let (mass, gravity) = weights.discs.get(index).copied().unwrap_or_else(|| {
                let mass = raw.max(heaviest * f64::from(disc::MASS_FLOOR));
                (mass, raw / mass)
            });
            let part = Part {
                centre: hub,
                shape: Shape::Ball { radius: f64::from(p.radius) },
                mass,
                inertia: None,
                gravity,
                friction: f64::from(p.friction),
                spin_loss: f64::from(disc::BALL_SPIN_DAMPING),
                joint: JointSpec { slider: false, origins: [hub, [0.0; 3]], axes: [axes, axes], limits: None },
                groups: None,
            };
            space.add_part(on.id, &part)
        });
        // Its ghost: a sphere of the definition's radius around the ball,
        // in 0x220 / -1, ignoring the ball and the body (`sub_1402B7DB0`).
        let ghost = made.and_then(|(ball, _)| {
            let on = piece(d.body)?;
            let centre = space.frame(ball)?.centre;
            space.add_ghost(ball, f64::from(d.params.wheel_radius), centre, &[ball, on.id])
        });
        if let Some((ball, _)) = made {
            placed.owned.push((ball, d.body));
        }
        placed.discs.push(made);
        placed.ghosts.push(ghost);
        placed.holds.push(Vec::new());
        placed.braked.push(false);
    }
    for d in &moving.doors {
        let made = piece(d.body).and_then(|on| {
            let p = &d.params;
            let centre = less(f64s(p.centre), on.centre);
            let axes = p.axes.map(f64s);
            // A sliding leaf's frame B is the box's own centre
            // (`sub_1402E9CF0`: `[rotY(pi/2) | 0]` in the box, 0x1402EA289),
            // so the slider stands at `0.25 * door_lower_limit` from the
            // start, where the box is made; a hinged leaf's is its pivot.
            let slides = p.motion == door::Motion::Slider;
            let origins = [less(f64s(p.origin), on.centre), if slides { [0.0; 3] } else { less(f64s(p.origin), f64s(p.centre)) }];
            let part = Part {
                centre,
                shape: Shape::Box { half: f64s(p.half), axes: p.box_axes.map(f64s) },
                mass: f64::from(LEAF_MASS),
                inertia: None,
                gravity: 1.0,
                friction: LEAF_FRICTION,
                spin_loss: LEAF_SPIN_LOSS,
                joint: JointSpec {
                    slider: p.motion == door::Motion::Slider,
                    origins,
                    axes: [axes, axes],
                    limits: Some(p.limits.map(f64::from)),
                },
                groups: None,
            };
            space.add_part(on.id, &part)
        });
        if let Some((leaf, _)) = made {
            placed.owned.push((leaf, d.body));
        }
        placed.doors.push(made);
    }
    for (index, k) in moving.skis.iter().enumerate() {
        let made = piece(k.body).and_then(|on| {
            let (mass, gravity) = weights.skis.get(index).copied().unwrap_or((ski::MASS, 1.0));
            let (part, turn) = ski_part(&k.params, on, mass, gravity);
            let (body, joint) = space.add_part_with_rotation(on.id, &part, turn)?;
            // `sub_1400F9600` at the build: the motor is on from the start.
            let (strength, target) = k.params.motor();
            space.drive_joint(joint, true, f64::from(strength), f64::from(target), false);
            Some((body, joint, part.joint.origins[0]))
        });
        // Its ghost: a sphere of `wheel_radius` on the ski, in 0x220 / -1,
        // ignoring the ski and the body (`sub_140333870`).
        let ghost = made.and_then(|(body, _, _)| {
            let on = piece(k.body)?;
            let centre = space.frame(body)?.centre;
            space.add_ghost(body, f64::from(k.params.radius), centre, &[body, on.id])
        });
        if let Some((ski, _, _)) = made {
            placed.owned.push((ski, k.body));
        }
        placed.skis.push(made);
        placed.ski_ghosts.push(ghost);
        placed.ski_records.push(Vec::new());
        placed.ski_held.push(0.0);
    }
    for p in &moving.plates {
        let made = piece(p.body).and_then(|on| {
            let com = on.centre.map(|v| v as f32);
            let part = Part {
                centre: p.centre(com),
                shape: Shape::Ball { radius: sw_core::logic::moving::PLATE_RADIUS },
                mass: sw_core::logic::moving::PLATE_MASS,
                inertia: None,
                gravity: 1.0,
                friction: sw_core::logic::moving::PLATE_FRICTION,
                spin_loss: 0.0,
                joint: JointSpec {
                    slider: true,
                    origins: [p.origin(com), [0.0; 3]],
                    axes: [columns(&p.frame_a()), columns(&p.frame_b())],
                    limits: Some(sw_core::logic::moving::PLATE_TRAVEL.map(f64::from)),
                },
                groups: Some(sw_core::logic::moving::PLATE_GROUPS),
            };
            let (body, joint) = space.add_part_with_rotation(on.id, &part, columns(&p.rotation))?;
            space.drive_joint(joint, true, f64::from(p.resistance), f64::from(sw_core::logic::moving::PLATE_SPEED), false);
            Some((body, joint))
        });
        if let Some((sphere, _)) = made {
            placed.owned.push((sphere, p.body));
        }
        placed.plates.push(made);
    }
    for w in &moving.winches {
        // `sub_1402F5B50`: the anchors kept as floats, the line from the
        // winch's anchor to 0.25 m out along its z, as long as that.
        let made = ropes.iter().find(|(pair, _)| *pair == w.pair as usize).and_then(|(_, [a, b])| {
            let (a, b) = (pieces.get(*a)?, pieces.get(*b)?);
            let anchors = [less(f64s(w.params.anchors[0]), a.centre), less(f64s(w.params.anchors[1]), b.centre)];
            let from = space.world_point(a.id, anchors[0])?;
            let to = space.world_point(a.id, add(anchors[0], f64s(w.params.out)))?;
            let length = (0..3).map(|i| (to[i] - from[i]) * (to[i] - from[i])).sum::<f64>().sqrt() as f32;
            space.add_soft_rope([a.id, b.id], anchors, [from, to], sw_core::rope::ROPE_RES, f64::from(sw_core::rope::ROPE_MASS), f64::from(length))
        });
        placed.ropes.push(made);
    }
    placed
}

/// The rest of what a state file has of a vehicle's parts, once their
/// bodies are where it has them: the winches' ropes as they hung, the
/// steered wheels' hinges as they were turned, the ghosts on their wheels
/// and skis, and where the joints stand now.
pub(super) fn put_back(space: &mut Space, placed: &Placed, ropes: &[(u32, Vec<RopeNode>)], moving: &mut Moving) {
    for (index, nodes) in ropes {
        if let Some(Some(rope)) = placed.ropes.get(*index as usize) {
            let nodes: Vec<[f64; 6]> = nodes.iter().map(|([x, y, z], [u, v, w])| [*x, *y, *z, f64::from(*u), f64::from(*v), f64::from(*w)]).collect();
            space.place_soft_rope(*rope, &nodes);
        }
    }
    let on_discs = placed.ghosts.iter().zip(placed.discs.iter().map(|made| made.map(|(ball, _)| ball)));
    let on_skis = placed.ski_ghosts.iter().zip(placed.skis.iter().map(|made| made.map(|(ski, _, _)| ski)));
    for (ghost, body) in on_discs.chain(on_skis) {
        if let (Some(ghost), Some(frame)) = (ghost, body.and_then(|b| space.frame(b))) {
            space.set_ghost_place(*ghost, frame.centre);
        }
    }
    read(space, placed, moving);
    for (d, made) in moving.discs.iter_mut().zip(&placed.discs) {
        if let Some((_, joint)) = made {
            space.turn_joint(*joint, d.params.steered_axes(&d.state).map(f64s));
            d.state.steered = d.state.steering_rotation;
            d.state.reading = space.joint_place(*joint).unwrap_or(d.state.reading);
        }
    }
    for (d, made) in moving.doors.iter_mut().zip(&placed.doors) {
        if let Some((_, joint)) = made {
            d.state.reading = space.joint_place(*joint).unwrap_or(d.state.reading);
        }
    }
}

/// The columns of a 3x3 f32 matrix of the original, as f64.
fn columns(m: &ski::M3) -> [[f64; 3]; 3] {
    [0, 1, 2].map(|c| [0, 1, 2].map(|i| f64::from(m[3 * c + i])))
}

/// A ski's body as the original makes it on the host (`sub_140333870`):
/// two spheres of 0.2 m at z = +-1 of its own frame, turned as the
/// component, at its hub; the hinge's frames `[turn Ry(pi/2) | hub]` on the
/// piece and `[Ry(pi/2) | 0]` on the ski, limits `-+0.2`; and the turn it is
/// put in with.
fn ski_part(p: &ski::Params, on: &Piece, mass: f64, gravity: f64) -> (Part, [[f64; 3]; 3]) {
    let com = on.centre.map(|v| v as f32);
    let hub = p.hub(com).map(f64::from);
    let swing = f64::from(0.0f32 - ski::SWING);
    let part = Part {
        centre: hub,
        shape: Shape::Balls(vec![([0.0, 0.0, ski::BALL_AT], ski::BALL_RADIUS), ([0.0, 0.0, -ski::BALL_AT], ski::BALL_RADIUS)]),
        mass,
        inertia: None,
        gravity,
        friction: f64::from(ski::FRICTION),
        spin_loss: f64::from(ski::SPIN_DAMPING),
        joint: JointSpec { slider: false, origins: [hub, [0.0; 3]], axes: [columns(&p.frame_a()), columns(&ski::Params::frame_b())], limits: Some([swing, -swing]) },
        groups: None,
    };
    (part, columns(&p.turn()))
}

/// The ball of a ray-cast wheel as the original makes it on the host
/// (`sub_1402BC300`, `read_wheels.md` 1.1; [`sw_core::drive::wheel::BALL_SHARE`]):
/// at the hub without the double wheel's shift, on a hinge about the axle
/// with collisions between it and its body off.
fn ball_part(p: &WheelParams, on: &Piece) -> Part {
    let (radius, mass) = p.ball();
    let hub = less(f64s(p.seat), on.centre);
    let [fa, fb] = p.ball_axes().map(|axes| axes.map(f64s));
    Part {
        centre: hub,
        shape: Shape::Ball { radius: f64::from(radius) },
        mass: f64::from(mass),
        inertia: None,
        // The world's gravity, set at creation and never changed.
        gravity: 1.0,
        friction: f64::from(wheel::BALL_FRICTION),
        spin_loss: f64::from(wheel::BALL_SPIN_DAMPING),
        joint: JointSpec { slider: false, origins: [hub, [0.0; 3]], axes: [fa, fb], limits: None },
        groups: Some(WHEEL_BALL_GROUPS),
    }
}

/// After a tick in which the drive ticked: each ray-cast wheel's ball put
/// at its hub less its suspension's offset, its velocities kept, and its
/// hinge's frame on the body turned by the steering and moved with it
/// (`sub_1402BD050`, 0x1402BF269 .. 0x1402BF72E). Not for a wheel whose
/// axle is not across its body (step 3 skips it).
///
/// What the wheel tells of itself in message 18 is not this placement but
/// the ball as the step before the last left it ([`Placed::wheel_ball_poses`]).
/// Recorded (`preset_tractor_drive3`, truth3-handshake): the wheels'
/// elements lie one tick's motion behind the hubs - 0.23 m behind at
/// 13.7 m/s, 1.4 cm above them per 0.83 m/s of fall - and a front wheel's
/// suspension offset in them is the one of a tick earlier than the body's
/// motion says (at the touchdown, the left one's 0.055 against 0.032 a tick
/// before here and -0.104 in the same tick).
/// A ball that [`move_balls`] put somewhere else: where it was, where it
/// is now, and its radius.
#[derive(Debug, Clone, Copy)]
pub(super) struct Moved {
    pub(super) from: [f64; 3],
    pub(super) to: [f64; 3],
    pub(super) radius: f64,
}

pub(super) fn move_balls(space: &mut Space, placed: &Placed, pieces: &[Piece], piece_of: &[usize], drive: &Train) -> Vec<Moved> {
    let mut moved = Vec::new();
    for (w, made) in drive.wheels.iter().zip(&placed.balls) {
        let (Some((ball, joint)), true) = (made, w.params.enabled) else { continue };
        let Some(on) = piece_of.get(w.body as usize).and_then(|p| pieces.get(*p)) else { continue };
        let Some(frame) = space.frame(on.id) else { continue };
        let (at, axes) = w.params.ball_place(&w.state);
        let local = less(f64s(at), on.centre);
        let turned = crate::vehicle::rotate(frame.rotation, local);
        let to = [0, 1, 2].map(|i| frame.centre[i] + turned[i]);
        if let Some(was) = space.frame(*ball) {
            moved.push(Moved { from: was.centre, to, radius: f64::from(w.params.radius) });
        }
        // The ball keeps its own turn (0x1402BF6B9: only the translation
        // of its matrix is replaced).
        space.place_body(*ball, to);
        space.set_hinge_frame(*joint, local, axes.map(f64s));
    }
    moved
}

/// Step B's tyre model of every class-4 wheel (`sw_core::drive::disc::slip`)
/// over what its ghost overlapped in the last step, and the ghost put
/// where the ball now is for the next. `own` are the vehicle's bodies,
/// which a wheel's tyre does not hold on to; `pieces` and `piece_of` its
/// pieces, whose `group` mass bounds the forces.
pub(super) fn slip(space: &mut Space, placed: &mut Placed, own: &[BodyId], pieces: &[Piece], piece_of: &[usize], moving: &Moving) {
    if !moving.ticked() {
        return;
    }
    for (index, d) in moving.discs.iter().enumerate() {
        let (Some(Some((ball, _))), Some(Some(ghost))) = (placed.discs.get(index), placed.ghosts.get(index)) else { continue };
        let Some(on) = piece_of.get(d.body as usize).and_then(|p| pieces.get(*p)) else { continue };
        let (Some(b), Some(body)) = (space.frame(*ball), space.frame(on.id)) else { continue };
        let f32s = |v: [f64; 3]| v.map(|x| x as f32);
        let points = touches(space, *ghost, own);
        let body_frame = frame_of(body.centre, body.rotation);
        // `Mr e_axis` turned by the body's f64 matrix (0x1402B8E9C).
        let axle = [0, 1, 2].map(|k| {
            let (a, m) = (f64s(d.params.axle), &body_frame.axes);
            a[0] * m[0][k] + a[1] * m[1][k] + a[2] * m[2][k]
        });
        let brake = placed.braked[index];
        let ball_now = disc::Ball { centre: b.centre, velocity: f32s(b.velocity), spin: f32s(b.spin) };
        let pushes = disc::slip(&d.params, &mut placed.holds[index], &points, &ball_now, &body_frame, axle, brake, on.group as f32);
        for push in pushes {
            if push.on_ball {
                space.push(*ball, push.force, push.at, Wake::Never);
            } else {
                space.push(on.id, push.force, push.at, Wake::OnChange);
            }
        }
        placed.braked[index] = d.state.is_on;
        space.set_ghost_place(*ghost, b.centre);
    }
}

/// What a ghost overlapped in the last step, as step B of a class-4 wheel
/// and of a ski read it: `own` (the vehicle's bodies) and things that are
/// no rigid body come without what they are.
fn touches(space: &Space, ghost: Ghost, own: &[BodyId]) -> Vec<disc::Point> {
    let f32s = |v: [f64; 3]| v.map(|x| x as f32);
    space
        .ghost_touches(ghost)
        .into_iter()
        .map(|t| {
            let other = match t.body {
                _ if !t.rigid => None,
                Some(id) if own.contains(&id) => None,
                Some(id) => space.frame(id).map(|f| disc::Other {
                    object: object_of(Some(id)),
                    frame: frame_of(f.centre, f.rotation),
                    centre: f.centre,
                    velocity: f32s(f.velocity),
                    spin: f32s(f.spin),
                }),
                // The object of the ground touched: a tile mesh, a
                // sea-floor patch, each a record of its own.
                None => t.ground.map(|g| disc::Other {
                    object: GROUND_OBJECTS | u64::from(g.id),
                    frame: disc::Frame64 { origin: g.origin, axes: g.axes },
                    centre: g.origin,
                    velocity: [0.0; 3],
                    spin: [0.0; 3],
                }),
            };
            disc::Point { at: t.at, normal: t.normal.map(|v| v as f32), other }
        })
        .collect()
}

/// Step B of every ski (`sub_1403343E0`) after the logic's tick took its
/// steering: the hinge's frame on the piece turned by the steering, the
/// sideways grip over what its ghost overlapped in the last step
/// ([`ski::slide`]), the ghost put on the ski for the next, and the ski
/// roused when its steering moved while it rests. `own` are the vehicle's
/// pieces; the ski's own vehicle's bodies and parts are passed over
/// (`obj+192`'s vehicle is the ski's, 0x1403347A0). A touched ghost of
/// another vehicle's wheel or ski (no rigid body) is passed over too: the
/// original takes it with what its wrapper holds (`obj+120..+176`), which
/// was not read.
pub(super) fn skis(space: &mut Space, placed: &mut Placed, own: &[BodyId], pieces: &[Piece], piece_of: &[usize], moving: &Moving) {
    if !moving.ticked() || placed.skis.is_empty() {
        return;
    }
    let mut ours: Vec<BodyId> = own.to_vec();
    ours.extend(placed.bodies());
    let f32s = |v: [f64; 3]| v.map(|x| x as f32);
    for (index, k) in moving.skis.iter().enumerate() {
        let Some(Some((body, joint, origin))) = placed.skis.get(index).copied() else { continue };
        let Some(on) = piece_of.get(k.body as usize).and_then(|p| pieces.get(*p)) else { continue };
        let angle = k.state.angle;
        space.set_hinge_frame(joint, origin, columns(&k.params.steered_frame(angle)));
        let (Some(s), Some(b)) = (space.frame(body), space.frame(on.id)) else { continue };
        let body_frame = frame_of(b.centre, b.rotation);
        let axle = ski::axle(k.params.across(angle), &body_frame);
        if let Some(Some(ghost)) = placed.ski_ghosts.get(index).copied() {
            let points = touches(space, ghost, &ours);
            let now = ski::Body { centre: s.centre, velocity: f32s(s.velocity), spin: f32s(s.spin) };
            for push in ski::slide(&k.params, &mut placed.ski_records[index], &points, &now, &body_frame, axle, on.group as f32) {
                if push.on_ski {
                    space.push(body, push.force, push.at, Wake::Never);
                } else {
                    space.push(on.id, push.force, push.at, Wake::OnChange);
                }
            }
            space.set_ghost_place(ghost, s.centre);
        }
        if ski::rouse(&mut placed.ski_held[index], angle, s.asleep) {
            space.wake(body);
        }
    }
}

/// A number for a thing a wheel's tyre touches: a body's (odd), or one of
/// the ground's objects (this bit and its number).
pub(super) fn object_of(body: Option<BodyId>) -> u64 {
    use std::hash::{Hash, Hasher};
    body.map_or(GROUND_OBJECTS, |id| {
        let mut h = std::collections::hash_map::DefaultHasher::new();
        id.hash(&mut h);
        (h.finish() | 1) & !GROUND_OBJECTS
    })
}

pub(super) const GROUND_OBJECTS: u64 = 1 << 63;

/// A body's frame as the original's f64 matrix has it: its centre of mass
/// and the columns of its turn.
pub(super) fn frame_of(centre: [f64; 3], rotation: [f32; 4]) -> disc::Frame64 {
    let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|e| crate::vehicle::rotate(rotation, e));
    disc::Frame64 { origin: centre, axes }
}

/// Tells the parts' joints what the logic's last tick made of their
/// inputs, if they ticked in it.
pub(super) fn command(space: &mut Space, placed: &Placed, moving: &mut Moving) {
    // The winches' ropes in the sea (`sub_1402F65F0`, every tick): each
    // node under the water's height gets its lift for the next step.
    for made in placed.ropes.iter().flatten() {
        for (node, at) in space.soft_rope_nodes(*made).into_iter().enumerate() {
            if (f64::from(space.water_height(at[0], at[2]) as f32) - at[1]) as f32 > 0.0 {
                space.soft_rope_force(*made, node as u32, [0.0, f64::from(sw_core::rope::NODE_LIFT), 0.0]);
            }
        }
    }
    if !moving.ticked() {
        return;
    }
    for (d, made) in moving.discs.iter_mut().zip(&placed.discs) {
        let Some((_, joint)) = made else { continue };
        let c = d.state.command;
        let mut wake = disc::is_moving(&d.state);
        if d.state.steered != d.state.steering_rotation {
            space.turn_joint(*joint, d.params.steered_axes(&d.state).map(f64s));
            d.state.steered = d.state.steering_rotation;
            wake = true;
        }
        space.drive_joint(*joint, c.on, f64::from(c.strength), f64::from(c.target), wake);
    }
    for (d, made) in moving.doors.iter_mut().zip(&placed.doors) {
        let Some((_, joint)) = made else { continue };
        let c = d.state.command;
        space.drive_joint(*joint, c.on, f64::from(c.strength), f64::from(c.target), d.state.wake);
        d.state.wake = false;
    }
    for (w, made) in moving.winches.iter().zip(&placed.ropes) {
        let Some(rope) = made else { continue };
        space.set_soft_rope_length(*rope, f64::from(w.state.command.target));
    }
}

/// Drives the rotors' and propellers' blades at the speed each turns,
/// after a tick of the vehicle's drive: the motor is on only while the
/// part is on a torque island (`comp+472`).
pub(super) fn command_rotors(space: &mut Space, placed: &Placed, drive: &Train) {
    let joined = |slot: u32| drive.net.slots.get(slot as usize).is_some_and(|s| s.joined());
    let rotors = drive.rotors.iter().map(|r| (r.blades, r.state.render_rotation_vel, r.slot));
    let propellers = drive.propellers.iter().map(|p| (p.blades, p.state.render_rotation_vel, p.slot));
    for ((blades, render, slot), made) in rotors.zip(&placed.rotors).chain(propellers.zip(&placed.propellers)) {
        let (Some(b), Some((_, joint))) = (blades, made) else { continue };
        let speed = b.speed(render) / spin_share(&b, space.is_bullet());
        let on = joined(slot);
        space.drive_joint(*joint, on, f64::from(BLADE_MOTOR_IMPULSE), f64::from(speed), on && speed != 0.0);
    }
}

/// Where the parts' joints stand after the world's step.
pub(super) fn read(space: &Space, placed: &Placed, moving: &mut Moving) {
    for (d, made) in moving.discs.iter_mut().zip(&placed.discs) {
        if let Some((_, joint)) = made {
            d.state.reading = space.joint_position(*joint).unwrap_or(d.state.reading);
        }
    }
    for (d, made) in moving.doors.iter_mut().zip(&placed.doors) {
        if let Some((_, joint)) = made {
            d.state.reading = space.joint_position(*joint).unwrap_or(d.state.reading);
        }
    }
    // The winch's tick measures its two anchors in the world (0x1402F6700).
    for (w, made) in moving.winches.iter_mut().zip(&placed.ropes) {
        if let Some([a, b]) = made.and_then(|rope| space.soft_rope_ends(rope)) {
            w.state.reading = (0..3).map(|i| (b[i] - a[i]) * (b[i] - a[i])).sum::<f64>().sqrt();
        }
    }
}

/// Where the pressure plates' sliders stand after the world's step
/// (`J+288`, written after every step by `sub_1400F44D0`).
pub(super) fn read_plates(space: &Space, placed: &Placed, logic: &mut sw_core::logic::Logic) {
    for (index, made) in placed.plates.iter().enumerate() {
        if let Some((_, joint)) = made {
            if let Some(at) = space.joint_position(*joint) {
                logic.set_plate(index as u32, at as f32);
            }
        }
    }
}

/// The hubs of a vehicle's class-4 wheels, in its grid: these wheels are
/// balls of their own and no discs of the hull.
pub(super) fn hubs(moving: Option<&Moving>) -> Vec<[f32; 3]> {
    moving.map_or_else(Vec::new, |m| m.discs.iter().map(|d| d.params.hub).collect())
}

#[cfg(test)]
mod tests {
    use super::super::Physics;
    use crate::vehicle::{Definition, Vehicle};
    use sw_core::definition::{Catalog, ComponentDefinition, LogicNode, Surface, Voxel, Wheel};
    use sw_core::drive::attributes::Attributes;
    use sw_core::space::BodyId;
    use sw_proto::Transform;

    fn cell(position: [i32; 3]) -> Voxel {
        Voxel { position, flags: 1, shape: 0 }
    }

    fn node(is_output: bool, kind: u32) -> LogicNode {
        LogicNode { is_output, kind, position: [0; 3] }
    }

    /// Blocks, a lever, an electric motor whose shaft comes out of its +x
    /// face, and a small wheel of the older kind as the game's
    /// `wheel_small` (axle along its y, the hub 0.45 m out, a "Brake", an
    /// "RPS" shaft out of its -y face, a "Variable Brake", a "Steering").
    fn catalog() -> Catalog {
        let mut catalog = Catalog::empty();
        catalog.insert("01_block", ComponentDefinition { class: 0, mass: 1.0, voxels: vec![cell([0; 3])], ..Default::default() });
        catalog.insert("heavy", ComponentDefinition { class: 0, mass: 20.0, voxels: vec![cell([0; 3])], ..Default::default() });
        catalog.insert(
            "lever",
            ComponentDefinition { class: 8, button_type: 4, mass: 1.0, voxels: vec![cell([0; 3])], nodes: vec![node(true, 1)], node_orientations: vec![0], ..Default::default() },
        );
        let shaft = |orientation| Surface { position: [0; 3], orientation, rotation: 0, shape: 3, trans_type: 1 };
        catalog.insert(
            "motor",
            ComponentDefinition {
                class: 31,
                mass: 2.0,
                voxels: vec![cell([0; 3])],
                nodes: vec![node(false, 1), node(false, 2)],
                node_orientations: vec![0, 0],
                surfaces: vec![shaft(0)],
                drive: Attributes { electric_type: 0, force_emitter_max_force: 60.0, electric_magnitude: 1.0, ..Attributes::default() },
                ..Default::default()
            },
        );
        let mut wheel = ComponentDefinition {
            class: 4,
            mass: 5.0,
            voxels: vec![cell([0; 3])],
            nodes: vec![node(false, 0), node(false, 2), node(false, 1), node(false, 1)],
            node_orientations: vec![0, 3, 0, 0],
            surfaces: vec![shaft(3)],
            wheel: Some(Wheel { radius: 0.58, width: 0.58, centre: [0.0, 0.45, 0.0] }),
            ..Default::default()
        };
        wheel.drive.constraint_axis = 1;
        wheel.drive.constraint_pos_parent = [0.0, 0.45, 0.0];
        catalog.insert("wheel_small", wheel);
        catalog
    }

    /// The rotation that turns a component's y onto the grid's +x, its z
    /// staying z.
    const Y_TO_X: &str = "0,-1,0,1,0,0,0,0,1";
    const PLAIN: &str = "1,0,0,0,1,0,0,0,1";
    const TURNED: &str = "-1,0,0,0,1,0,0,0,-1";

    /// A cart: a plate of heavy blocks 5 wide (x) and 7 long (z), a wheel
    /// of the older kind on each side at each end, each rear wheel driven
    /// by a motor beside it, a lever (standing at `throttle`) on the
    /// motors' number inputs.
    fn cart(throttle: f32) -> String {
        cart_with(throttle, true)
    }

    /// The same, with or without the motors (without, the blocks where
    /// they were).
    fn cart_with(throttle: f32, motors: bool) -> String {
        let mut c = String::new();
        let mut put = |name: &str, t: u8, r: &str, [x, y, z]: [i32; 3]| {
            c += &format!("<c d=\"{name}\" t=\"{t}\"><o r=\"{r}\"><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>");
        };
        for x in -2i32..=2 {
            for z in -3i32..=3 {
                if !(x.abs() == 2 && z.abs() == 3) && !(x.abs() == 1 && z == -3) {
                    put("heavy", 0, PLAIN, [x, 0, z]);
                }
            }
        }
        for z in [-3, 3] {
            // The left ones mirrored along their y, as players build them.
            put("wheel_small", 0, Y_TO_X, [2, 0, z]);
            put("wheel_small", 2, Y_TO_X, [-2, 0, z]);
        }
        // The rear motors, their shafts facing the wheels beside them.
        if motors {
            put("motor", 0, PLAIN, [1, 0, -3]);
            put("motor", 0, TURNED, [-1, 0, -3]);
        } else {
            put("heavy", 0, PLAIN, [1, 0, -3]);
            put("heavy", 0, PLAIN, [-1, 0, -3]);
        }
        c += &format!("<c d=\"lever\"><o r=\"{PLAIN}\"><starting_lever_value value=\"{throttle}\"/><max_lever_value value=\"1\"/><vp y=\"1\"/></o></c>");
        let links = "<logic_node_link type=\"1\"><voxel_pos_0 y=\"1\"/><voxel_pos_1 x=\"1\" z=\"-3\"/></logic_node_link>\
                     <logic_node_link type=\"1\"><voxel_pos_0 y=\"1\"/><voxel_pos_1 x=\"-1\" z=\"-3\"/></logic_node_link>";
        format!("<vehicle><bodies><body unique_id=\"1\"><components>{c}</components></body></bodies><logic_node_links>{links}</logic_node_links></vehicle>")
    }

    fn vehicle(text: &str, catalog: &mut Catalog, id: u32, pos: [f64; 3]) -> Vehicle {
        let mut definition = Definition::parse(text, Some(catalog)).unwrap();
        let mut logic = definition.logic.take();
        if let Some(logic) = logic.as_mut() {
            logic.set_infinite_batteries(true);
        }
        Vehicle { transform: Transform { pos, ..Transform::default() }, definition, logic, ..crate::vehicle::tests::small(id) }
    }

    /// Ground: a slope falling along +z, one in ten, about z = 0 at the
    /// height 100; and beside it a flat piece at 100.
    fn grounds(physics: &mut Physics) {
        let slope = |x: f64, z: f64| [x, 100.0 - 0.1 * z, z];
        let flat = |x: f64, z: f64| [x, 100.0, z];
        // Wound so that they face up.
        let mut corners = vec![slope(-50.0, -50.0), slope(50.0, 50.0), slope(50.0, -50.0), slope(-50.0, -50.0), slope(-50.0, 50.0), slope(50.0, 50.0)];
        corners.extend([flat(150.0, -50.0), flat(250.0, 50.0), flat(250.0, -50.0), flat(150.0, -50.0), flat(150.0, 50.0), flat(250.0, 50.0)]);
        assert_eq!(physics.space.add_ground(&corners), 4);
    }

    /// Under Bullet, as on a live server: a cart without motors let
    /// down onto the 1-in-10 slope rolls down it, one with its motors at
    /// full throttle drives on the flat ground, and one let fall half a
    /// metre onto the slope with its motors at throttle 0 stays where it
    /// lands: its rear wheels are on the motors' islands, whose speed is
    /// the motors' own (they weigh `force_emitter_max_force` 60 in the
    /// island against the wheel's 0.05 x 5, `sub_1403132A0`), and step C
    /// holds each such wheel's hinge to it with 1000 times the island's
    /// mass a sub-step (`sub_1402BA420` 0x1402BA537, `read_wheels.md`
    /// 5.3). (Each piece read in IDA; no recording of such a cart.)
    #[test]
    fn a_cart_on_old_wheels_rolls_down_a_slope_and_is_driven_by_its_motors() {
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, a_cart_rolls_and_drives);
    }

    fn a_cart_rolls_and_drives() {
        let mut catalog = catalog();
        // One standing on the slope without motors, one on the flat
        // ground with them at full throttle, one dropped on the slope with
        // them at 0.
        let mut vehicles = vec![
            vehicle(&cart_with(0.0, false), &mut catalog, 1, [-20.0, 100.47, 0.0]),
            vehicle(&cart(1.0), &mut catalog, 2, [200.0, 100.47, 0.0]),
            vehicle(&cart(0.0), &mut catalog, 3, [20.0, 101.0, 0.0]),
        ];
        for (v, islands) in vehicles.iter().zip([0, 2, 2]) {
            let logic = v.logic.as_ref().unwrap();
            assert_eq!(logic.moving().discs.len(), 4);
            // The driven one's rear wheels are on their motors' islands.
            let net = &logic.drive().net;
            println!("physics: cart islands {:?} weights {:?} body {:?} hull {:?}", net.islands.len(), v.definition.weights.discs, v.definition.weights.body, v.definition.hull.as_ref().map(|h| h.mass));
            assert_eq!(logic.drive().net.islands.len(), islands, "{:?}", logic.drive().net.islands);
        }
        let mut physics = Physics::new(None, Vec::new());
        grounds(&mut physics);
        for v in &mut vehicles {
            assert!(physics.add(v));
        }
        let start: Vec<[f64; 3]> = vehicles.iter().map(|v| v.transform.pos).collect();
        let mut seen = Vec::new();
        for tick in 1..=360 {
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            if tick % 60 == 0 {
                seen.push(vehicles.iter().map(|v| v.transform.pos.map(|p| (p * 100.0).round() / 100.0)).collect::<Vec<_>>());
            }
        }
        let moved = |i: usize| {
            let (a, b) = (start[i], vehicles[i].transform.pos);
            ((b[0] - a[0]).powi(2) + (b[2] - a[2]).powi(2)).sqrt()
        };
        let speeds: Vec<f32> = vehicles.iter().map(|v| v.logic.as_ref().unwrap().moving().discs[0].state.rotation_speed).collect();
        // The free cart: its speed each second, and the line `a = g' - k v`
        // through its accelerations. A vehicle body whose water is
        // inactive is damped by `D = 0.4` (`read_aero.md` 0.2): Bullet's
        // `v *= 0.6 ^ dt`, k = -ln 0.6 = 0.51 /s; downhill g sin(atan 0.1)
        // = 0.995 m/s2 less what the balls' turning and the tyres take.
        let z: Vec<f64> = seen.iter().map(|s| s[0][2]).collect();
        let v: Vec<f64> = z.windows(2).map(|w| w[1] - w[0]).collect();
        let a: Vec<f64> = v.windows(2).map(|w| w[1] - w[0]).collect();
        let vm: Vec<f64> = v.windows(2).map(|w| 0.5 * (w[0] + w[1])).collect();
        let n = a.len() as f64;
        let (mv, ma) = (vm.iter().sum::<f64>() / n, a.iter().sum::<f64>() / n);
        let k = -vm.iter().zip(&a).map(|(x, y)| (x - mv) * (y - ma)).sum::<f64>() / vm.iter().map(|x| (x - mv).powi(2)).sum::<f64>();
        let g = ma + k * mv;
        println!(
            "physics: carts in 6 s: free on the slope {:.2} m, a = {g:.3} - {k:.3} v; driven on the flat {:.2} m; motors at 0 on the slope {:.2} m; front wheels {speeds:.2?} rad/s; each second {seen:?}",
            moved(0),
            moved(1),
            moved(2)
        );
        assert!(vehicles[0].transform.pos[2] - start[0][2] > 5.0, "{seen:?}");
        assert!((0.35..0.7).contains(&k) && (0.8..1.05).contains(&g), "a = {g} - {k} v: {seen:?}");
        assert!(moved(1) > 3.0, "{seen:?}");
        assert!(moved(2) < 0.5, "{seen:?}");
        // Still on its wheels, upright (heading off a little: the body is
        // damped by its water's `D`, its wheels' balls are not - as in the
        // original, read_aero.md 1.1).
        for v in &vehicles {
            assert!(v.transform.rot[1].abs() < 0.4 && v.transform.rot[0].abs() < 0.2 && v.transform.rot[2].abs() < 0.2, "{:?}", v.transform.rot);
        }
    }

    /// What the cart does when it is let fall onto the slope from half a
    /// metre and when it is put on it, under each backend, with its motors
    /// at throttle 0 and without motors: its height, its way down the
    /// slope, its turn about x, and its mean acceleration down the slope
    /// from the second to the fourth second against `g sin = 0.995`.
    #[test]
    #[ignore = "a measurement for the port of the class-4 wheel (read_wheels.md 5); needs the feature `bullet`"]
    fn how_a_cart_on_old_wheels_lands() {
        use sw_core::space::{with_backend, Backend};
        for backend in [Backend::Rapier, Backend::Bullet] {
            for (y, motors) in [(101.0, true), (100.47, true), (100.47, false)] {
                with_backend(backend, || {
                    let mut catalog = catalog();
                    let mut vehicles = vec![vehicle(&cart_with(0.0, motors), &mut catalog, 1, [0.0, y, 0.0])];
                    let mut physics = Physics::new(None, Vec::new());
                    grounds(&mut physics);
                    assert!(physics.add(&mut vehicles[0]));
                    let mut line = String::new();
                    let mut z = [0.0; 3];
                    for tick in 1..=360 {
                        physics.tick_logic(&mut vehicles, tick);
                        physics.step(&mut vehicles, tick);
                        let (p, r) = (vehicles[0].transform.pos, vehicles[0].transform.rot);
                        if tick % 60 == 0 {
                            line += &format!(" {}s:y{:.3},z{:.2},rx{:.3}", tick / 60, p[1], p[2], r[0]);
                        }
                        match tick {
                            120 => z[0] = p[2],
                            180 => z[1] = p[2],
                            240 => z[2] = p[2],
                            _ => {}
                        }
                    }
                    // Along the slope: z / cos.
                    let along = 1.0 / (1.0f64 / 1.01f64.sqrt());
                    let a = (z[2] - 2.0 * z[1] + z[0]) * along;
                    println!("physics: cart {} put on the 1-in-10 slope at {y} under {backend:?}: acceleration 2-4 s {a:.3} m/s2 (g sin = 0.995);{line}", if motors { "with motors at 0" } else { "without motors" });
                });
            }
        }
    }

    /// A ski as the game's `ski` (`wheel_radius` 0.25, `constraint_pos_parent`
    /// (0, 0.25, 0), one number input "Steering").
    fn ski_catalog() -> Catalog {
        let mut catalog = catalog();
        let mut ski = ComponentDefinition { class: 40, mass: 12.0, voxels: vec![cell([0; 3])], nodes: vec![node(false, 1)], node_orientations: vec![0], wheel_radius: 0.25, ..Default::default() };
        ski.drive.constraint_pos_parent = [0.0, 0.25, 0.0];
        catalog.insert("ski", ski);
        let plate = ComponentDefinition {
            class: 16,
            logic_gate_type: 58,
            mass: 1.0,
            voxels: vec![cell([0; 3])],
            nodes: vec![node(true, 0)],
            node_orientations: vec![0],
            ..Default::default()
        };
        catalog.insert("plate", plate);
        catalog.insert("medium", ComponentDefinition { class: 0, mass: 5.0, voxels: vec![cell([0; 3])], ..Default::default() });
        catalog
    }

    /// A sled: a plate of plain blocks 5 wide (x) and 7 long (z) at y 1,
    /// a ski under it on each side, along z, hung upside down as players
    /// put them (the ski's y down); turned by `r`.
    fn sled() -> String {
        let mut c = String::new();
        for x in -2i32..=2 {
            for z in -3i32..=3 {
                c += &format!("<c d=\"01_block\"><o r=\"{PLAIN}\"><vp x=\"{x}\" y=\"1\" z=\"{z}\"/></o></c>");
            }
        }
        for x in [-2, 2] {
            c += &format!("<c d=\"ski\"><o r=\"1,0,0,0,-1,0,0,0,-1\"><vp x=\"{x}\"/></o></c>");
        }
        format!("<vehicle><bodies><body unique_id=\"1\"><components>{c}</components></body></bodies></vehicle>")
    }

    /// Under Bullet: a sled whose skis lie along a 1-in-5 slope slides down
    /// it (its spheres' friction is 0.1); one turned across it is held by
    /// its skis' sideways grip (`sub_1403343E0`) and goes much less far.
    #[test]
    fn a_sled_slides_along_its_skis_and_grips_across_them() {
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, || {
            let mut catalog = ski_catalog();
            let quarter = std::f32::consts::FRAC_1_SQRT_2;
            let mut along = vehicle(&sled(), &mut catalog, 1, [-20.0, 0.0, 0.0]);
            let mut across = vehicle(&sled(), &mut catalog, 2, [20.0, 0.0, 0.0]);
            across.transform.rot = [0.0, quarter, 0.0, quarter];
            assert_eq!(along.logic.as_ref().unwrap().moving().skis.len(), 2);
            let mut physics = Physics::new(None, Vec::new());
            // A slope falling along +z, one in five.
            let slope = |x: f64, z: f64| [x, 100.0 - 0.2 * z, z];
            let corners = vec![slope(-50.0, -50.0), slope(50.0, 50.0), slope(50.0, -50.0), slope(-50.0, -50.0), slope(-50.0, 50.0), slope(50.0, 50.0)];
            assert_eq!(physics.space.add_ground(&corners), 2);
            // Standing on it: the spheres' bottom 0.45 m under the blocks'
            // middle.
            for v in [&mut along, &mut across] {
                v.transform.pos[1] = 100.0 - 0.2 * v.transform.pos[2] + 0.75;
            }
            let mut vehicles = vec![along, across];
            for v in &mut vehicles {
                assert!(physics.add(v));
            }
            let start: Vec<[f64; 3]> = vehicles.iter().map(|v| v.transform.pos).collect();
            for tick in 1..=240 {
                physics.tick_logic(&mut vehicles, tick);
                physics.step(&mut vehicles, tick);
            }
            let moved: Vec<f64> = vehicles.iter().zip(&start).map(|(v, s)| ((v.transform.pos[0] - s[0]).powi(2) + (v.transform.pos[2] - s[2]).powi(2)).sqrt()).collect();
            println!("physics: sleds on a 1-in-5 slope in 4 s: along their skis {:.2} m, across {:.2} m", moved[0], moved[1]);
            assert!(vehicles.iter().all(|v| v.transform.pos.iter().all(|p| p.is_finite())));
            assert!(moved[0] > 2.0 && moved[1] < 0.5 * moved[0], "{moved:?}");
        });
    }

    /// A static deck of 5 x 5 cells with a pressure plate in each corner,
    /// and a slab of 5 x 5 blocks of `block` let down onto the plates'
    /// spheres after a second, level on the four. Returns whether a plate
    /// said "pressed" before the slab, the lowest slider's place then, and
    /// for each tick after it how many plates said "pressed" and where the
    /// lowest slider stood.
    fn plate_under(block: &str) -> (bool, f32, Vec<(usize, f32)>) {
        let mut catalog = ski_catalog();
        let mut deck = String::new();
        for x in -2i32..=2 {
            for z in -2i32..=2 {
                let kind = if x.abs() == 2 && z.abs() == 2 { "plate" } else { "01_block" };
                deck += &format!("<c d=\"{kind}\"><o r=\"{PLAIN}\"><vp x=\"{x}\" z=\"{z}\"/></o></c>");
            }
        }
        let text = format!("<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components>{deck}</components></body></bodies></vehicle>");
        let mut slab = String::new();
        for x in -2i32..=2 {
            for z in -2i32..=2 {
                slab += &format!("<c d=\"{block}\"><o r=\"{PLAIN}\"><vp x=\"{x}\" z=\"{z}\"/></o></c>");
            }
        }
        let slab = format!("<vehicle><bodies><body unique_id=\"1\"><components>{slab}</components></body></bodies></vehicle>");
        let mut vehicles = vec![vehicle(&text, &mut catalog, 1, [0.0, 50.0, 0.0])];
        assert_eq!(vehicles[0].logic.as_ref().unwrap().moving().plates.len(), 4);
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicles[0]));
        let pressed = |vehicles: &[Vehicle]| {
            let logic = vehicles[0].logic.as_ref().unwrap();
            logic.gates().iter().filter(|g| logic.on_off(g.bools + 2)).count()
        };
        let plate = |vehicles: &[Vehicle]| vehicles[0].logic.as_ref().unwrap().gates().iter().map(|g| g.plate).fold(f32::MAX, f32::min);
        for tick in 1..=60 {
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
        }
        let free = (pressed(&vehicles), plate(&vehicles));
        // The slab's underside just over the sphere's top (50.375).
        let mut weight = vehicle(&slab, &mut catalog, 2, [0.0, 50.51, 0.0]);
        assert!(physics.add(&mut weight));
        vehicles.push(weight);
        let mut last = Vec::new();
        for tick in 61..=300 {
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            last.push((pressed(&vehicles), plate(&vehicles)));
        }
        (free.0 > 0, free.1, last)
    }

    /// Under Bullet: a pressure plate's sphere names its component, and so
    /// the body that is on; a class-4 wheel's ball names none.
    #[test]
    fn a_part_names_its_component_or_none() {
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, || {
            let mut catalog = ski_catalog();
            let block = |name: &str, x: i32| format!("<c d=\"{name}\"><o r=\"{PLAIN}\"><vp x=\"{x}\"/></o></c>");
            let deck = format!("<vehicle><bodies><body unique_id=\"1\"><components>{}{}</components></body><body unique_id=\"2\"><components>{}{}</components></body></bodies></vehicle>", block("heavy", 0), block("heavy", 1), block("heavy", 10), block("plate", 11));
            let mut physics = Physics::new(None, Vec::new());
            let mut vehicles = [vehicle(&deck, &mut catalog, 1, [0.0, 50.0, 0.0]), vehicle(&cart(0.0), &mut catalog, 2, [50.0, 50.0, 0.0])];
            for v in &mut vehicles {
                assert!(physics.add(v));
            }
            let named = |at: usize, id: BodyId| {
                let logic = vehicles[at].logic.as_ref().unwrap();
                physics.bodies[at].parts.component_body(id, logic.drive())
            };
            let sphere = physics.bodies[0].parts.plates[0].unwrap().0;
            assert_eq!(named(0, sphere), Some(1));
            let ball = physics.bodies[1].parts.discs[0].unwrap().0;
            assert_eq!(named(1, ball), None);
            // A pad goes through the sphere when it is on the sphere's own
            // body, and holds on to it from another; the ball it always holds.
            assert!(physics.passed_by_pad(0, 1, sphere, vehicles[0].logic.as_ref().unwrap()));
            assert!(!physics.passed_by_pad(0, 0, sphere, vehicles[0].logic.as_ref().unwrap()));
            assert!(!physics.passed_by_pad(1, 0, ball, vehicles[1].logic.as_ref().unwrap()));
        });
    }

    /// Under Bullet: pressure plates (100 N each) say nothing while free or
    /// under a slab of 25 kg on four (62 N each), and "pressed" under one of
    /// 125 kg (312 N each), pushed in to their stop. There the slider's
    /// motor (toward +10 m/s) and its lower limit share one row, which
    /// stock Bullet 2.87 then leaves without the motor's force bound
    /// (`btSliderConstraint::getInfo2NonVirtual`): the plates throw the
    /// slab up again. That is what the original's parameters give in its
    /// Bullet; it was not seen in the game.
    /// Every blade's box is turned, not mirrored, whatever the rotor's
    /// mount and mirror flags (`blade_axes`).
    #[test]
    fn a_rotors_blade_boxes_are_rotations() {
        let drive = sw_core::drive::attributes::Attributes {
            force_emitter_blade_physics_length: 1.25,
            force_emitter_blade_height: 0.22,
            force_emitter_rotation_speed: 3.0,
            ..Default::default()
        };
        for rotation in [[1, 0, 0, 0, 1, 0, 0, 0, 1], [1, 0, 0, 0, 0, 1, 0, -1, 0], [0, 1, 0, -1, 0, 0, 0, 0, 1]] {
            for mirror in 0..8u8 {
                let mount = sw_core::drive::Mount::new([0, 6, 23], rotation, mirror, [0.0; 3]);
                let b = super::RotorBlades::of(0, &drive, 0.5, 4, &mount).unwrap();
                for (_, out) in b.blades() {
                    let [x, y, z] = super::blade_axes(super::f64s(out), super::f64s(b.axis));
                    let det = x[0] * (y[1] * z[2] - y[2] * z[1]) - x[1] * (y[0] * z[2] - y[2] * z[0]) + x[2] * (y[0] * z[1] - y[1] * z[0]);
                    assert!((det - 1.0).abs() < 1e-6, "{rotation:?} {mirror}: {det}");
                }
            }
        }
    }

    /// The blades' body is made at the hub and its boxes stand
    /// `height / (n + 1)` over its middle, the hinge's frame on it that
    /// middle's place the other way (`sub_1402505D0`; the original's test
    /// quad falls 0.8 of the blades' height times their share of the mass in
    /// its first ticks, v1.15.33).
    #[test]
    fn a_rotors_blades_start_at_the_hub() {
        let drive = sw_core::drive::attributes::Attributes {
            force_emitter_blade_physics_length: 1.25,
            force_emitter_blade_height: 0.5,
            ..Default::default()
        };
        let identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let made = |turned: [i32; 9]| {
            let mount = sw_core::drive::Mount::new([0, 4, 0], turned, 0, [0.0; 3]);
            let b = super::RotorBlades::of(0, &drive, 0.5, 4, &mount).unwrap();
            super::active_blades_part(&b, [0.0, 0.25, 0.0], (10.0, 1.0), 0b1111, identity, true).unwrap()
        };
        // Upright, and a tail rotor's: the same body in the part's own frame.
        for (turned, axis) in [([1, 0, 0, 0, 1, 0, 0, 0, 1], [0.0, 1.0, 0.0]), ([0, 1, 0, -1, 0, 0, 0, 0, 1], [-1.0, 0.0, 0.0])] {
            let (part, axes) = made(turned);
            assert_eq!(axes[1].map(f64::abs), <[f64; 3]>::map(axis, f64::abs), "{axes:?}");
            assert_eq!(part.centre, [0.0, 0.75, 0.0]);
            assert_eq!(part.joint.origins[0], [0.0, 0.75, 0.0]);
            assert!((part.joint.origins[1][1] + 0.4).abs() < 1e-6, "{:?}", part.joint.origins);
            assert_eq!(part.joint.axes[1][2], [0.0, 1.0, 0.0]);
            let super::Shape::Boxes(boxes) = part.shape else { panic!() };
            assert!(boxes.len() == 4 && boxes.iter().all(|(at, _, _)| (at[1] - 0.1).abs() < 1e-6), "{boxes:?}");
        }
    }

    #[test]
    fn a_pressure_plate_is_pressed_by_a_weight() {
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, || {
            // After the slab: the most plates pressed at once, and the
            // lowest place of a slider.
            let summary = |last: &[(usize, f32)]| (last.iter().map(|l| l.0).max().unwrap_or(0), last.iter().map(|l| l.1).fold(f32::MAX, f32::min));
            let (free, free_at, light) = plate_under("01_block");
            let (_, _, medium) = plate_under("medium");
            println!("physics: four pressure plates: free {free} at {free_at:.3} m; after the slab (most pressed at once, lowest place) under 25 kg {:?}, 125 kg {:?}", summary(&light), summary(&medium));
            assert!(!free && free_at > -0.1, "{free_at}");
            assert!(summary(&light).0 == 0 && summary(&light).1 > -0.1, "{light:?}");
            assert!(summary(&medium).0 == 4 && summary(&medium).1 < -0.19, "{medium:?}");
        });
    }

    /// The same under Bullet, where the rope is the original's soft body
    /// (`sw_core::space::Space::add_soft_rope`).
    #[test]
    fn a_winch_lets_a_load_down_and_draws_it_up_under_bullet() {
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, a_winch_lets_a_load_down_and_draws_it_up);
    }

    #[test]
    fn a_winch_lets_a_load_down_and_draws_it_up() {
        let mut catalog = catalog();
        let mut winch = ComponentDefinition {
            class: 20,
            flags: 0x40,
            mass: 10.0,
            voxels: vec![cell([0; 3])],
            nodes: vec![node(false, 0), node(false, 0), node(true, 1)],
            node_orientations: vec![0, 0, 0],
            voxel_location_child: [0, -1, 0],
            ..Default::default()
        };
        winch.drive.constraint_pos_parent = [0.0, -0.125, 0.0];
        winch.drive.constraint_pos_child = [0.0, 0.125, 0.0];
        winch.moving.cable_length = 10.0;
        catalog.insert("winch_a", winch);
        catalog.insert("winch_b", ComponentDefinition { class: 7, flags: 0x80, mass: 5.0, voxels: vec![cell([0; 3])], ..Default::default() });
        // A static beam with the winch under it; below, the hook and a
        // heavy block on a body of their own.
        let mut beam = String::new();
        for x in -3..=3 {
            beam += &format!("<c d=\"01_block\"><o r=\"{PLAIN}\"><vp x=\"{x}\" y=\"10\"/></o></c>");
        }
        let text = format!(
            "<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components>{beam}\
             <c d=\"winch_a\"><o r=\"{PLAIN}\" input_velocity=\"1\"><vp y=\"9\"/></o></c></components></body>\
             <body unique_id=\"2\"><components><c d=\"winch_b\"><o r=\"{PLAIN}\"><vp y=\"8\"/></o></c>\
             <c d=\"heavy\"><o r=\"{PLAIN}\"><vp y=\"7\"/></o></c></components></body></bodies></vehicle>"
        );
        let mut vehicles = vec![vehicle(&text, &mut catalog, 3, [0.0, 50.0, 0.0])];
        let assembly = vehicles[0].definition.assembly.clone().expect("two pieces");
        assert_eq!((assembly.pieces.len(), assembly.ropes.len()), (2, 1));
        assert_eq!(vehicles[0].logic.as_ref().unwrap().moving().winches.len(), 1);
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicles[0]));
        let w = vehicles[0].logic.as_ref().unwrap().moving().winches[0];
        let (up, down) = (w.up as usize, w.down as usize);
        let load = |vehicles: &[Vehicle]| vehicles[0].poses.get(1).map_or(f64::NAN, |p| p.0[1]);
        let mut heights = Vec::new();
        for tick in 1..=480 {
            // Down for four seconds, then up for two; then still.
            let (u, d) = (tick > 240 && tick <= 360, tick <= 240);
            let (bools, _, _) = vehicles[0].logic.as_mut().unwrap().values_mut();
            bools[up] = u;
            bools[down] = d;
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            if [60, 240, 360, 480].contains(&tick) {
                heights.push((tick, (load(&vehicles) * 1000.0).round() / 1000.0, vehicles[0].logic.as_ref().unwrap().moving().winches[0].state.cable_position));
            }
        }
        println!("physics: a winch under a static beam lets its load down for 4 s and draws it up for 2 s: (tick, load's height, cable) {heights:?}");
        let [(_, first, _), (_, lowest, cable_out), (_, raised, cable_in), (_, last, _)] = heights[..] else { panic!() };
        // Out 0.004 m a tick for 240 ticks, in for 120.
        assert!((cable_out - 1.21).abs() < 0.02 && (cable_in - 0.73).abs() < 0.02, "{heights:?}");
        assert!(first - lowest > 0.7, "{heights:?}");
        assert!(raised - lowest > 0.35 && (last - raised).abs() < 0.1, "{heights:?}");
    }

    /// Every kind of part with a body of its own, falling and turning as
    /// it is let go: loaded again each is where it was relative to its
    /// vehicle, with its speeds, also where the vehicle was moved in
    /// between, and goes on as one that was never let go.
    #[test]
    fn the_parts_bodies_go_on_as_they_were_let_go() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let mut catalog = Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let part = |name: &str, [x, y, z]: [i32; 3]| format!("<c d=\"{name}\"><o r=\"{PLAIN}\"><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>");
        let kinds = ["wheel_small", "wheel_advanced_3", "wheel_advanced_3_sus", "ski", "train_wheels", "hatch", "door_dock_small", "door_manual_small", "door_manual_sliding_small"];
        let mut body: String = (-3..=3).map(|x| part("01_block_weight", [x, 0, -1])).collect::<String>() + &part("winch_a", [0; 3]);
        body += &kinds.iter().enumerate().map(|(i, name)| part(name, [20 * (i as i32 + 1), 0, 0])).collect::<String>();
        let text = format!(
            "<vehicle><bodies><body unique_id=\"1\"><components>{body}</components></body><body unique_id=\"2\"><components>{}{}</components></body></bodies></vehicle>",
            part("winch_b", [0, 1, 2]),
            part("01_block_weight", [0, 1, 3])
        );
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, || {
            let mut runs: Vec<(Physics, Vec<Vehicle>)> = (0..3).map(|_| (Physics::new(None, Vec::new()), vec![vehicle(&text, &mut catalog, 4, [0.0, 500.0, 0.0])])).collect();
            let tick = |(physics, vehicles): &mut (Physics, Vec<Vehicle>), tick: u32| {
                physics.tick_logic(vehicles, tick);
                physics.step(vehicles, tick);
            };
            for run in &mut runs {
                assert!(run.0.add(&mut run.1[0]));
                for t in 1..=60 {
                    if t == 20 {
                        let bodies = run.0.bodies_to_keep(4).unwrap().1.bodies;
                        let ids: Vec<BodyId> = run.0.bodies[0].parts.kept_bodies().map(|b| b.2).collect();
                        for (id, (_, _, kept)) in ids.into_iter().zip(bodies) {
                            run.0.space.set_frame(id, kept.centre, kept.rotation, kept.velocity.map(f64::from), [1.0, 3.0, 0.0]);
                        }
                    }
                    tick(run, t);
                }
            }
            let kept = |run: &(Physics, Vec<Vehicle>)| {
                let (pieces, parts) = run.0.bodies_to_keep(4).unwrap();
                crate::streamer::Saved { transform: run.1[0].transform, pieces, parts }
            };
            let readings = |run: &(Physics, Vec<Vehicle>)| {
                let moving = run.1[0].logic.as_ref().unwrap().moving();
                moving.discs.iter().map(|d| d.state.reading).chain(moving.doors.iter().map(|d| d.state.reading)).collect::<Vec<_>>()
            };
            let was = kept(&runs[0]);
            for kind in crate::streamer::PartKind::ALL {
                assert!(was.parts.bodies.iter().any(|b| b.0 == kind), "{kind:?}");
            }
            assert!(was.parts.ropes.len() == 1 && was.parts.bodies.len() == kinds.len(), "{:?}", was.parts);
            let spins = |s: &crate::streamer::Saved| s.parts.bodies.iter().filter(|b| b.2.spin.iter().any(|v| v.abs() > 0.5)).count();
            assert!(spins(&was) > 0);
            // The second as it was, the third 300 m off and turned about y.
            let far = |a: [f64; 3], b: [f64; 3]| (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt();
            let there = Transform { pos: [300.0, was.transform.pos[1], 40.0], rot: [0.0, 0.6, 0.0, 0.8] };
            for (run, to) in runs[1..].iter_mut().zip([was.transform, there]) {
                run.0.remove(4);
                run.1[0].transform = to;
                run.1[0].streamed.saved = Some(was.written());
                let read = readings(run);
                assert!(run.0.add(&mut run.1[0]));
                let now = kept(run);
                let expected = was.written().put_at(&to);
                let all = |s: &crate::streamer::Saved| s.pieces.iter().copied().chain(s.parts.bodies.iter().map(|b| b.2)).collect::<Vec<_>>();
                for (a, b) in all(&now).iter().zip(&all(&expected)) {
                    assert!(far(a.centre, b.centre) < 1e-5 && far(a.velocity.map(f64::from), b.velocity.map(f64::from)) < 1e-4 && far(a.spin.map(f64::from), b.spin.map(f64::from)) < 1e-4, "{a:?}, not {b:?}");
                    assert!((0..4).map(|k| a.rotation[k] * b.rotation[k]).sum::<f32>().abs() > 0.99999, "{a:?}, not {b:?}");
                }
                for ((x, v), (y, w)) in now.parts.ropes[0].1.iter().zip(&expected.parts.ropes[0].1) {
                    assert!(far(*x, *y) < 1e-5 && far(v.map(f64::from), w.map(f64::from)) < 1e-4);
                }
                for (a, b) in readings(run).iter().zip(&read) {
                    assert!((a - b).abs() < 0.05, "{:?}, not {read:?}", readings(run));
                }
            }
            // As far from each other as in the one never let go.
            for t in 61..=90 {
                runs.iter_mut().for_each(|run| tick(run, t));
            }
            let from_first = |s: &crate::streamer::Saved| s.parts.bodies.iter().map(|b| far(b.2.centre, s.pieces[0].centre)).collect::<Vec<_>>();
            let never = kept(&runs[0]);
            for run in &runs[1..2] {
                let now = kept(run);
                for (a, b) in from_first(&now).iter().zip(&from_first(&never)) {
                    assert!((a - b).abs() < 0.02, "{:?}, not {:?}", from_first(&now), from_first(&never));
                }
                assert_eq!(spins(&now), spins(&never));
            }
        });
    }

    /// The game's tractor (`SW_GAME_ROM`): its sliding door
    /// (`door_manual_sliding_small`, class 51) is opened by hand
    /// (request 86) and shut again.
    #[test]
    fn the_tractors_sliding_door_opens_and_shuts() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::Path::new(&rom);
        let mut catalog = Catalog::new(rom.join("data/definitions"));
        let text = String::from_utf8_lossy(&std::fs::read(rom.join("data/preset_vehicles_advanced/preset_tractor.xml")).unwrap()).into_owned();
        let mut vehicles = vec![vehicle(&text, &mut catalog, 4, [200.0, 103.0, 0.0])];
        let doors = vehicles[0].logic.as_ref().unwrap().moving().doors.clone();
        assert_eq!(doors.len(), 1, "{doors:?}");
        let door = doors[0];
        let voxel = door.params.origin.map(|v| (v * 4.0).round() as i32);
        let mut physics = Physics::new(None, Vec::new());
        grounds(&mut physics);
        assert!(physics.add(&mut vehicles[0]));
        let share = |vehicles: &[Vehicle]| vehicles[0].logic.as_ref().unwrap().moving().doors[0].share();
        let mut seen = Vec::new();
        for tick in 1..=480 {
            if tick == 120 || tick == 300 {
                assert!(vehicles[0].logic.as_mut().unwrap().set_manual_door(door.body, voxel, tick == 120));
            }
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            if tick % 30 == 0 {
                seen.push((tick, (share(&vehicles) * 100.0).round() / 100.0));
            }
        }
        println!("physics: the tractor's sliding door, opened by hand at tick 120 and shut at 300: (tick, share open) {seen:?}");
        let at = |t: u32| seen.iter().find(|(tick, _)| *tick == t).map_or(f32::NAN, |s| s.1);
        assert!(at(120) < 0.05, "{seen:?}");
        assert!(at(270) > 0.95, "{seen:?}");
        assert!(at(480) < 0.05, "{seen:?}");
    }
}
