//! The world the vehicles move in: gravity, the ground, the sea.
//!
//! The original runs Bullet in double precision, one sixtieth of a second
//! per tick whatever the real time was, with a gravity of 10 m/s2
//! (`reference/notes/physics_overview.md`, sections 1 and 4). Here the same
//! is done with another library of the same kind: what comes out is not the
//! original's motion to the millimetre, but a thing falls, lands, rests and
//! floats as it does there.
//!
//! * A vehicle is one rigid body made of the boxes of its [`Hull`].
//! * The ground is triangles ([`crate::ground`]); below everything lies a
//!   flat sea floor.
//! * The sea is flat, at height 0. Each cell of a hull that is under it
//!   pushes up with the weight of the water it displaces, where water is
//!   as heavy as the original has it for the vehicle's mass: a tenth of
//!   real water up to two tonnes, a twentieth from 25 tonnes.
//! * What drives a vehicle - wheels, propellers, rudders - is worked out
//!   elsewhere ([`crate::drive`]) and comes in as forces that act for one
//!   step ([`Space::push`]). For that the world can be asked what a ray
//!   meets ([`Space::cast_ray`]), how a body moves ([`Space::frame`],
//!   [`Space::velocity_at`]) and where the water is
//!   ([`Space::water_height`]).

use crate::hash::HashMap;

use rapier3d_f64::prelude::*;

use crate::buoyancy::CellTree;
use crate::definition::VOXEL;
use crate::flight::air;
use crate::hull::Hull;
use crate::joint::{self, Assembly};
use crate::skin::{self, Skin};
use crate::waves::Ocean;

mod flight;
mod parts;
pub use parts::{Part, Shape};
mod wheels;
pub use wheels::{Ghost, GhostTouch, GroundObject, WHEEL_BALL_GROUPS};
mod moving_ground;
pub mod rods;
pub mod characters;
pub mod movables;
pub mod npcs;
mod pads;
mod rays;
mod trees;
pub use characters::CharacterBodies;
pub use moving_ground::GroundPiece;
pub mod backend;
pub use backend::{backend, joined_collide, set_backend, with_backend, with_bullet_settings, Backend, BACKEND, BULLET_RATE};
#[cfg(feature = "bullet")]
mod bullet;
#[cfg(feature = "bullet")]
use bullet::{mesh_made, Made, MeshMade, Side};
#[cfg(not(feature = "bullet"))]
mod no_bullet;
#[cfg(not(feature = "bullet"))]
use no_bullet::{mesh_made, Made, MeshMade, Side};
mod ground_made;
pub use ground_made::GroundMade;

/// Simulated time per step: the original's, per tick.
pub const STEP: f64 = 1.0 / 60.0;
/// What a body's own gravity is counted in (`obj+16`: 10 as made, less by
/// the mass-ratio rule). The world's is `gravity` of [`crate::constants`],
/// also 10 without a mod's file; each tick a body gets
/// [`crate::flight::air::body_gravity`] of the two.
pub const GRAVITY: f64 = 10.0;
/// The friction the original sets on tile meshes, and of parts that state
/// none; a vehicle's body has `vehicle_friction` ([`crate::constants`], the
/// same). Where two things touch, the two multiply.
const FRICTION: f64 = 0.8;
/// A voxel's box is this much smaller on each side.
const SHRINK: f64 = 0.002;
/// A floor under everything, below the deepest the sea's own floor goes
/// (about 312 m; `crate::ground::sea_floor`): what falls through a gap
/// stops here. Rapier's only: under Bullet there is none, as in the
/// original (`space/bullet.rs`, `Side::chosen`).
const SEA_FLOOR: f64 = -400.0;
/// Whether the ground's triangle meshes get the library's fix for
/// internal edges, which also makes them oriented: a shape that reaches
/// behind a triangle is pushed out to its front, through whatever is in
/// the way. Off: the original's meshes (`btBvhTriangleMeshShape`,
/// `physics_overview.md` 3.2) are plain triangles, met from either side,
/// that push a shape out the shortest way; a shape wholly inside a closed
/// mesh is pushed by nothing. With it on, presets dropped on the base
/// were thrown up from the ground (missiles 2.5-3.2 m, the semi-trailer
/// 3 m into the sea) where the recorded original's lay still; with it off
/// they land within 2 cm of the original. What it would smooth - shapes
/// catching on the seams between triangles - the original has
/// `btTriangleInfoMap` for, whose contact callback was not seen to be set
/// (UNVERIFIED).
pub const GROUND_EDGES_FIXED: bool = false;
/// How fast water slows a hull that is wholly under it, per second,
/// sideways and in its spin. A stand-in for the original's drag on the
/// faces of a hull (`physics_overview.md`, 4.3), UNVERIFIED: up and down
/// the original's damping does it ([`DAMPING_IN_WATER`]).
const WATER_DRAG: f64 = 4.0;
/// The damping field `D` of a compact body in the water (`B+2772`,
/// `sub_14039C300` 0x14039ca09..0x14039ca2e; `read_aero.md` 1.2): this,
/// and this times the share of its volume under water - only for a body
/// whose skin is smaller than 0.9 of a cube's of as many cells; any other
/// body keeps what `D` held (0 from its making, 0.4 once it was inactive).
const DAMPING_IN_WATER: f64 = 0.2;
const DAMPING_SUBMERGED: f64 = 0.4;
/// Below this volume, m3, the share under water is not taken
/// (`dword_1409AD304`).
const MIN_VOLUME: f64 = 0.01;
/// What the surroundings keep off the wind, 0 to 1 (`sub_1401D7AA0`,
/// `read_water.md` 7.1): the largest of the shelter zones around a place.
/// [?] Who fills the list of zones was not read; with none it is 0.
pub const SHELTER: f32 = 0.0;

/// The wind of a body whose frame is at `at` (`sub_1403CBAE0`): the
/// weather's sample there with its tornadoes, `out[5..7]` of
/// `sub_1401D81F0(W, out, at, 1)` (its height's thinning and the storms'
/// gusts in it), less the shelter.
pub fn body_wind(weather: &crate::weather::Weather, at: [f64; 3]) -> [f32; 3] {
    weather.sample_with(at, true).wind.map(|w| w * (1.0 - SHELTER))
}

/// The height at which the weights of what a vehicle carries are gone:
/// they are scaled by `clamp(1 - y / 40000, 0, 1)` (`fluids.md`, 5.1).
const HIGH: f64 = 40_000.0;
/// Whether the water and the air act on a hull's outer faces as in the
/// original ([`crate::skin`]: pressure, suction, viscous drag, slamming,
/// the water's own motion, and above 15 m/s the air's drag and lift), in
/// place of [`WATER_DRAG`]. False goes back to the stand-in. The default
/// of every new world; [`Space::set_skin_forces`] changes it for one. On:
/// with it the starter boat drives within a tenth of the original's recording.
pub const SKIN_FORCES: bool = true;


/// What a cubic metre of water weighs for a vehicle of this mass, in
/// kilograms (`buoyancy_mass_multiplier` and `_modifier`): a tenth of real
/// water for a light vehicle, down to a twentieth from 25 tonnes.
pub fn water_density(mass: f64) -> f64 {
    let game = crate::constants::get();
    f64::from(game.water_density) / f64::from(game.buoyancy_divisor(mass as f32))
}

/// A vehicle in the space.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct BodyId(RigidBodyHandle);

impl BodyId {
    /// A number that is this body's alone while it lives (never 0): for
    /// telling objects apart where only their identity matters.
    pub fn key(self) -> u64 {
        let (index, generation) = self.0.into_raw_parts();
        ((u64::from(generation) << 32) | u64::from(index)) + 1
    }

    /// The body of a [`BodyId::key`], which may be gone by now; none for 0.
    pub fn of_key(key: u64) -> Option<BodyId> {
        let raw = key.checked_sub(1)?;
        Some(BodyId(RigidBodyHandle::from_raw_parts(raw as u32, (raw >> 32) as u32)))
    }
}

/// Where a body is and how it moves.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Motion {
    /// The origin of the vehicle's grid.
    pub position: [f64; 3],
    /// x, y, z, w.
    pub rotation: [f32; 4],
    pub velocity: [f64; 3],
    pub asleep: bool,
}

struct Floating {
    /// The centre of mass of the rigid body in the grid: the point it is
    /// at.
    centre: [f64; 3],
    /// The share of gravity it was made with (the mass-ratio rule's).
    gravity: f64,
    /// It is of a vehicle that flies ([`Space::set_flying`]).
    flying: bool,
    /// What its tanks hold ([`Hull::carried`]): where from the centre of
    /// mass, in the body's directions, and how many newtons down.
    carried: Vec<([f64; 3], f64)>,
    /// The sum of the water's forces it was last given while awake, and
    /// whether the water reached it when last looked at.
    last: Vector,
    wetted: bool,
    /// The water object of each original body the rigid body is made of
    /// (`body+1848`): each with its own cells, skin, mass and gravity.
    bodies: Vec<Wet>,
}

/// One original body's water object as the world keeps it
/// (`read_water.md` 0-3, `read_volumes_fluids.md` 2.1).
struct Wet {
    /// Its cells and skin, in the vehicle's grid.
    cells: std::sync::Arc<CellTree>,
    skin: std::sync::Arc<Skin>,
    /// Its centre of mass in the grid.
    centre: [f64; 3],
    /// Its mass and gravity after the mass-ratio rule (`B+2376`, `B+2380`
    /// as a share of 10 m/s2).
    mass: f64,
    gravity: f64,
    /// Kilograms of water per cubic metre for it: `1000 / k(mass)`.
    density: f64,
    /// A face looking down was entered and it has cells (`B+1556 && B+104`).
    active: bool,
    /// The damping's test: 0.9 of a cube's surface of `n` cells is more than
    /// its skin's area (`B+1948 > B+1944`, `read_water.md` 1.5).
    compact: bool,
    /// The worker's damping fields, kept from tick to tick: `D` (`B+2772`),
    /// the buoyancy damping (`B+2768`) and the spin's above 50 m/s
    /// (`B+2776`); all 0 when the body is made (`sub_1403A9890`).
    d: f32,
    buoyant: f32,
    spin: f32,
    /// Its solid voxels' box in the grid, metres (`body+1368`): none for a
    /// body with nothing solid, which then takes its cells'.
    bounds: Option<([f64; 3], [f64; 3])>,
    /// What its skin felt in the last step: force and moment about its
    /// centre of mass, in the world (for prints).
    felt: [[f64; 3]; 2],
}

impl Wet {
    fn of(water: &crate::hull::BodyWater, mass: f64, gravity: f64) -> Wet {
        let n = (water.skin.entries as f64 - 2.0).max(1.0);
        let cube = 0.9 * 6.0 * (n.cbrt() * 0.25).powi(2);
        let cell = f64::from(VOXEL);
        Wet {
            cells: std::sync::Arc::clone(&water.tree),
            skin: std::sync::Arc::clone(&water.skin),
            centre: water.centre,
            mass,
            gravity,
            density: water_density(mass),
            active: water.active(),
            compact: cube as f32 > water.skin.area,
            d: 0.0,
            buoyant: 0.0,
            spin: 0.0,
            felt: [[0.0; 3]; 2],
            bounds: water.bounds.map(|(lo, hi)| (lo.map(|v| f64::from(v) * cell - cell / 2.0), hi.map(|v| f64::from(v) * cell + cell / 2.0))),
        }
    }
}

/// A vehicle's rigid body, moving or not, as the search for the bodies that
/// others carry sees it ([`Space::find_carried`]): its centre of mass in the
/// grid, and each original body it is made of.
struct Hold {
    centre: [f64; 3],
    bodies: Vec<Cargo>,
}

struct Cargo {
    centre: [f64; 3],
    /// How many components it has (`body+936`): a body is carried by one that
    /// has more.
    components: usize,
    /// Its closed compartments' cells, sorted, each with its compartment, and
    /// the middle of the box around them with the square of its half diagonal.
    compartments: std::sync::Arc<Vec<([i32; 3], u32)>>,
    reach: Option<([f64; 3], f64)>,
    /// The water of the compartment of another body its centre is in, as the
    /// last step found it (`body+5216`..`+5236`).
    within: Option<Level>,
}

impl Cargo {
    fn of(water: &crate::hull::BodyWater) -> Cargo {
        let cell = f64::from(VOXEL);
        let reach = (!water.compartments.is_empty()).then(|| {
            let (mut low, mut high) = ([i32::MAX; 3], [i32::MIN; 3]);
            for (at, _) in water.compartments.iter() {
                for i in 0..3 {
                    low[i] = low[i].min(at[i]);
                    high[i] = high[i].max(at[i]);
                }
            }
            let half = [0, 1, 2].map(|i| f64::from(high[i] - low[i] + 1) * cell / 2.0);
            ([0, 1, 2].map(|i| f64::from(low[i] + high[i]) * cell / 2.0), half.iter().map(|h| h * h).sum())
        });
        Cargo { centre: water.centre, components: water.components, compartments: std::sync::Arc::clone(&water.compartments), reach, within: None }
    }
}

/// Water that stands at one height and moves as one: a compartment's round a
/// body that is carried in it (`B+2008`..`+2028`, `sub_1403EFF20`), or a sea
/// with no waves.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Level {
    height: f32,
    velocity: [f32; 3],
}

impl crate::buoyancy::Surface for Level {
    fn height(&self, _x: f64, _z: f64) -> f64 {
        f64::from(self.height)
    }
    fn range(&self, _lo: [f64; 2], _hi: [f64; 2]) -> (f64, f64) {
        (f64::from(self.height), f64::from(self.height))
    }
}

impl skin::Sea for Level {
    fn surface(&self, _x: f64, _z: f64) -> (f64, [f32; 3], [f32; 3]) {
        (f64::from(self.height), [0.0, 1.0, 0.0], self.velocity)
    }
    fn range(&self) -> (f64, f64) {
        (f64::from(self.height), f64::from(self.height))
    }
}

/// How high the water stands in a compartment of a body: the rigid body, the
/// place of the original body among those it is made of, which of its
/// compartments, and how the vehicle's grid lies ([`Space::step_launch_in`]).
pub type Levels<'a> = dyn Fn(BodyId, usize, u32, &crate::drive::BodyFrame) -> f32 + 'a;

/// Each body's mass and gravity (as a share of 10 m/s2) inside a rigid
/// body of the world, for its water's `k` and lift, from what the vehicle's
/// mass-ratio rule (`crate::joint::mass_ratio`, per cut vehicle, its extras
/// counted) gave the rigid bodies of its set: `scale` the rule's `s`
/// (`1 / gravity` of its heaviest member) and `top` the heaviest member's
/// mass in the world, `s * M`. A body is raised as the original raises it,
/// to at least a fortieth of the heaviest (`m' = max(s m, s M / 40)`,
/// `g = m / m'`); for a rigid body of one body this is the rule's own
/// value. A body of no mass (a static vehicle's first) keeps (0, 1).
pub fn body_weights(masses: &[f64], scale: f64, top: f64) -> Vec<(f64, f64)> {
    masses
        .iter()
        .map(|m| {
            if *m <= 0.0 {
                return (0.0, 1.0);
            }
            let raised = (scale * m).max(top / 40.0);
            (raised, m / raised)
        })
        .collect()
}

/// Whether every body gets the gravity the original sets anew each tick
/// from its height and its speed sideways (`flight.md`, 1.2 and 2.1:
/// `sub_1404F67E0` calls `setGravity` on every object of the scene with a
/// mass, whatever it is). When false, only the bodies of vehicles that fly
/// get it ([`Space::set_flying`]) and every other body falls at 10 m/s2.
/// The difference is small (9.9973 m/s2 at 15 m) but not nothing: a body
/// dropped from 3 m lands 1 mm lower and 0.002 m/s faster at 10, enough to
/// tip the tractor on island 43's runway edge (`PHYSICS_DIFFERENTIAL_TESTS.md`,
/// sixth round). Under Bullet the parts' bodies (balls, doors, discs) get
/// it too (`bullet_finish`). (The damping is every body's whatever this says:
/// `read_aero.md` 1.1.)
pub const AIR_FOR_EVERY_BODY: bool = true;

/// What a vehicle's wheels are in the world.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Wheels<'a> {
    /// Every wheel of the hull a disc of its full radius, held where it
    /// is mounted: the vehicle stands on them, and nothing rolls. For
    /// vehicles whose wheels nothing works out.
    Discs,
    /// For wheels that are worked out with rays and forces
    /// ([`crate::drive::wheel`]): no discs - one would carry the vehicle
    /// before the wheel's spring is reached, and brake it with the
    /// friction of a hull. In their place the slippery ball the original
    /// has inside each such wheel (`sub_1402BC300`: 0.65 of the wheel's
    /// radius, friction 0.001), which carries nothing as long as the
    /// springs hold and keeps the hub off the ground when they do not.
    /// None for an empty list.
    Cores(&'a [Core]),
    /// For a vehicle with wheels of both kinds: discs for those of the
    /// hull's wheels that discs names by their place in its list, the
    /// balls of cores for the others.
    Mixed { discs: &'a [usize], cores: &'a [Core] },
}

/// How a piece of a vehicle weighs and floats ([`Space::add_piece`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Weight {
    /// Its mass in the world, in kilograms, and the share of gravity it
    /// gets: the original's mass-ratio rule raises a light body's mass and
    /// lowers its gravity by as much (`physics_overview.md`, 2.2).
    pub mass: f64,
    pub gravity: f64,
    /// Solver iterations beyond the library's, for what it is joined to:
    /// the same for every piece of a vehicle.
    pub iterations: usize,
}

/// What [`Space::add_assembly`] put into the world.
#[derive(Debug, Clone, PartialEq)]
pub struct Placed {
    pub pieces: Vec<BodyId>,
    /// Each joint with the place of its pair among the vehicle's
    /// [`crate::joint::pairs`].
    pub joints: Vec<(usize, JointId)>,
}

/// Solver iterations beyond the library's four for the pieces of a
/// vehicle that has joints: a chain of impulse joints stretches with too
/// few.
pub const ASSEMBLY_ITERATIONS: usize = 4;
/// Sweeps over the constraints in each of those sub-steps beyond the
/// library's one. Bullet sweeps its joints ten times in each of its
/// sub-steps (`bullet_solver.md`, E.1), 10 to 30 times a tick against
/// our 8. Two more were tried: the 60-body chain test cost twice as much a
/// tick and held its frames 0.006 m together bending against 0.011 m;
/// not worth it while players' vehicles stand without.
pub const ASSEMBLY_PGS_ITERATIONS: usize = 0;

/// A joint between two bodies of the world.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct JointId(ImpulseJointHandle);

/// A rope of the world ([`Space::add_soft_rope`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct RopeId(u32);

/// A hinge or a slider, as the original makes them (`btHingeConstraint`,
/// `btSliderConstraint`; `reference/notes/joints.md`, 1 and 2.2).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointSpec {
    /// A hinge turns about the Z axis of its frames, a slider slides along
    /// their X axis.
    pub slider: bool,
    /// The frame on each body: its origin from the body's centre of mass
    /// and its X, Y and Z axes, of length one, all in the body's own
    /// directions.
    pub origins: [[f64; 3]; 2],
    pub axes: [[[f64; 3]; 3]; 2],
    /// Where it stops, in the original's sense: a hinge's angle as Bullet
    /// reads it back, a slider's place. The original's hinge limit is a
    /// `btAngularLimit` set with softness 0.9, bias 0.3 and relaxation 1.0
    /// (`sub_1400F3250`): a one-sided row only while the limit is passed,
    /// aiming at `0.3 * max(the approach speed reversed, 0.2 * 60 n * the
    /// overshoot)` - a stop that bounces back with 30 % of the speed it
    /// was met with and takes an overshoot back at 6 % a sub-step. The
    /// library's limit is a one-sided row too, only while passed, but
    /// with no bounce (restitution 0) and taking the overshoot back at the
    /// joint's own rate ([`joint_softness`], 20 % a Bullet sub-step):
    /// the bounce and the slower take-back are not reproduced. A hinge's
    /// limits that leave a whole turn or more free are none, as Bullet's
    /// (`btAngularLimit::test` never finds a deviation past half a turn).
    pub limits: Option<[f64; 2]>,
}

/// Bullet's hinge angle is the other way round from this library's: for
/// the second body turned by `t` about the hinge's axis, Bullet reads
/// `-t` (`joints.md`, 1: `a = atan2(yB . xA, yB . yA)`), the library `t`.
/// Every angle, speed and limit of a hinge passes through this, so that
/// the joint's motors and outputs work in the original's sense; that the
/// hinge then turns the way it does in the game rests on the note's
/// reading of Bullet and was not seen.
pub const HINGE_SENSE: f64 = -1.0;
/// How many sub-steps Bullet makes of a tick in the original: 1, 2 or 3
/// (`physics_timestep` 60, 120, 180; automatic by default, climbing while
/// the server is idle - `bullet_solver.md`, B.1). The first five ticks of
/// the recorded falls show all three: the helicopter 0.0415 m (1 sub-step
/// gives 0.0417), the tractor 0.0380 m (2: 0.0382), the container of the
/// second recording 0.0369 m (3: 0.0370). UNVERIFIED which one a server
/// with players runs at; taken at 3, the idle server's.
pub const BULLET_SUBSTEPS: f64 = 3.0;
/// A hinge's motor in the original is as strong as an impulse per
/// sub-step of the solver (`joints.md`, 1; `bullet_solver.md`, D.3). The
/// library wants a torque, which it bounds per sub-step of its own by
/// `torque * dt` (`GenericJoint::max_impulse`), so a whole tick's impulse
/// is `torque / 60`: the impulse times this rate.
pub const HINGE_SUBSTEP_RATE: f64 = 60.0 * BULLET_SUBSTEPS;
/// Whether the joints of a vehicle and the bonds of connectors correct
/// where they have come apart as slowly as Bullet does
/// ([`joint_softness`]), or at once as the library does by default.
pub const SOFT_JOINTS: bool = true;
/// How fast Bullet takes back a joint's error: a fifth of it in every
/// sub-step (`m_erp` 0.2; `bullet_solver.md`, E.2), `0.2 * 60 * n` a
/// second. The joint rows stay rigid in velocity (CFM 0).
const JOINT_CORRECTION: f64 = 0.2 * 60.0 * BULLET_SUBSTEPS;
/// The damping ratio of the joints' springs: large, so that what makes
/// them soft is the slow correction and hardly any give in velocity
/// (`cfm_factor` about 0.997). UNVERIFIED: a choice, not the original's.
const JOINT_DAMPING_RATIO: f64 = 10.0;

/// The library's spring for a joint that corrects [`JOINT_CORRECTION`]
/// of its error a second on the sub-steps a vehicle with joints is solved
/// in (the library's four and [`ASSEMBLY_ITERATIONS`] more): from
/// `erp_inv_dt = w / (h w + 2 zeta)`, `w = 2 zeta R / (1 - h R)`.
fn joint_softness() -> SpringCoefficients<f64> {
    let h = STEP / (4 + ASSEMBLY_ITERATIONS) as f64;
    let rate = JOINT_CORRECTION;
    let w = 2.0 * JOINT_DAMPING_RATIO * rate / (1.0 - h * rate);
    SpringCoefficients::new(w / std::f64::consts::TAU, JOINT_DAMPING_RATIO)
}

/// How the library's contacts take an overlap back, set to Bullet's rate.
/// The original (`bullet_solver.md` B.2, E.5): beyond the 5 cm slop
/// ([`CONTACT_SLOP`]), an overlap of 5 to 9 cm is taken back by Baumgarte
/// at `0.2 / h` a second into the real velocity, a deeper one by split
/// impulse at the same rate into pseudo-velocities that move the body and
/// are thrown away - no speed left - with no cap on how fast. The
/// library's contacts work the same way as split impulse throughout: a
/// biased solve whose bias velocity its stabilization pass takes back
/// out, so a deep overlap is pushed out without being thrown. Its rate is
/// the contact spring's `erp_inv_dt`, here set to `0.2 * 60 n` a second on
/// the library's four sub-steps of a body without joints (36 /s, about
/// half the overlap a tick, as Bullet's 1 - 0.8^3); on the eight of a
/// vehicle with joints it comes to 39 /s. Large damping ratio: rigid in
/// velocity, as Bullet's CFM 0. The cap on the corrective speed
/// (`max_corrective_velocity`, 3 m/s by default) is lifted, as Bullet's
/// split impulse has none. The same against the ground, as Bullet has
/// one rate for both. Not reproduced: the 5-9 cm band's speed (at most
/// 1.44 m/s in Bullet) and Bullet's turning share of the push
/// (`m_splitImpulseTurnErp` 0.1: the library pushes and turns alike).
fn contact_softness() -> SpringCoefficients<f64> {
    let h = STEP / 4.0;
    let rate = JOINT_CORRECTION;
    let w = 2.0 * JOINT_DAMPING_RATIO * rate / (1.0 - h * rate);
    SpringCoefficients::new(w / std::f64::consts::TAU, JOINT_DAMPING_RATIO)
}

/// How hard a motor holds its speed, within its strength: the library's
/// motors are springs; this one is all but rigid, as Bullet's are.
/// UNVERIFIED: a stand-in, not a number of the original's.
const MOTOR_FACTOR: f64 = 1.0e7;
/// The least change of a motor's speed that is passed on, radians or
/// metres a second.
const MOTOR_RESOLUTION: f64 = 1.0e-4;
/// Whether the two bodies of a vehicle's class-7 joint collide with each
/// other. They do in the original: every class-7 hinge or slider is made
/// with `nocollide = 0` (`sub_14026A840`, `read_joints_constraints.md`
/// 2.1; `read_collisions.md` 2.2), and nothing else filters the pair -
/// every vehicle body is group 1, mask 127. What makes that bearable
/// there is the shapes (boxes 2 mm short, slopes drawn in), the 5 cm slop
/// and an overlap that is pushed out without speed; with those in place
/// ([`CONTACT_SLOP`], [`crate::shape`], [`contact_softness`]) it is on.
/// It holds for joints made after it is set. The bodies that components
/// own - wheel balls, door leaves, rotor blades - do not meet the body
/// they hang on (their joints are made with `nocollide = 1`), and are
/// joined through [`Space::add_joint`], which never lets the two meet.
pub static JOINED_COLLIDE: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(true);
/// What tells the library's joints apart (`user_data`).
const HINGE: u128 = 1;
const SLIDER: u128 = 2;


/// The children of a piece's compound in the original's order, and the
/// size of the box of those that are not wheels ([`Space::add_piece`]).
fn piece_shapes(hull: &Hull, wheels: Wheels) -> (Vec<(Pose, SharedShape)>, [f64; 3]) {
    let voxel = f64::from(VOXEL);
    // The regions in the original's order (`sub_1403B9B70`): a box 2 mm
    // short on every face, or the hull of a region with slopes with
    // Bullet's margin around it, each at its middle.
    let mut made: HashMap<Vec<u64>, Option<SharedShape>> = HashMap::default();
    let mut boxes: Vec<(Pose, SharedShape)> = hull
        .regions
        .iter()
        .filter_map(|region| {
            let (lo, hi) = (region.lo, region.hi);
            let middle = region.middle();
            let at = Pose::from_translation(Vector::new(middle[0] - hull.centre[0], middle[1] - hull.centre[1], middle[2] - hull.centre[2]));
            match &region.points {
                None => {
                    let half = [0, 1, 2].map(|i| f64::from(hi[i] - lo[i] + 1) * voxel / 2.0 - SHRINK);
                    Some((at, SharedShape::cuboid(half[0], half[1], half[2])))
                }
                Some(points) => {
                    let key: Vec<u64> = points.iter().flatten().map(|v| v.to_bits()).collect();
                    let shape = made
                        .entry(key)
                        .or_insert_with(|| {
                            let points: Vec<Vector> = points.iter().map(|p| Vector::new(p[0], p[1], p[2])).collect();
                            SharedShape::round_convex_hull(&points, crate::shape::HULL_MARGIN)
                        })
                        .clone()?;
                    Some((at, shape))
                }
            }
        })
        .collect();
    // The boxes seats and the like add of their own (`bb_physics`,
    // definition flag 0x400; `read_body_build.md` 4.1), turned as their
    // component is - the turn's own directions, should a player have
    // stretched it.
    boxes.extend(hull.extra.iter().map(|extra| {
        let at = [0, 1, 2].map(|i| f64::from(extra.centre[i]) - hull.centre[i]);
        let [x, y, z] = extra.axes.map(|a| Vector::new(a[0].into(), a[1].into(), a[2].into()).normalize_or_zero());
        let turn = if x == Vector::ZERO || y == Vector::ZERO || z == Vector::ZERO {
            Rotation::IDENTITY
        } else {
            Rotation::from_mat3(&Matrix::from_cols(x, y, z)).normalize()
        };
        let half = extra.half.map(|h| f64::from(h).max(1e-3));
        (Pose::from_parts(Vector::new(at[0], at[1], at[2]), turn), SharedShape::cuboid(half[0], half[1], half[2]))
    }));
    // The original's inertia (`btCompoundShape::calculateLocalInertia`,
    // `sub_14076B1E0`; `read_body_build.md` 6): that of a solid box as
    // large as the compound's box in the body's own axes - its boxes
    // 2 mm short, its hulls with their margin, the seats' boxes in, the
    // wheels (bodies of their own there) out - at the final mass.
    let bounds = boxes.iter().fold(None, |sum: Option<(Vector, Vector)>, (pose, shape)| {
        let b = shape.compute_aabb(pose);
        Some(match sum {
            Some((lo, hi)) => (lo.min(b.mins), hi.max(b.maxs)),
            None => (b.mins, b.maxs),
        })
    });
    // A body with no child at all - all of its solid voxels slopes a
    // player flattened to make them vanish, which leave nothing of
    // their cells (`crate::region`) - has the inertia of an empty
    // compound: stock Bullet's `btCompoundShape::getAabb` gives half
    // extents of 0 when there are no children, so the box is of size 0
    // (and the body cannot turn).
    let size = match bounds {
        Some((lo, hi)) => [hi.x - lo.x, hi.y - lo.y, hi.z - lo.z],
        None => [0.0; 3],
    };
    // The wheels: discs held where they are mounted. They neither turn
    // nor spring yet, but the vehicle stands on them and not on its
    // belly with the wheels in the ground.
    let is_disc = |index: usize| match wheels {
        Wheels::Discs => true,
        Wheels::Cores(_) => false,
        Wheels::Mixed { discs, .. } => discs.contains(&index),
    };
    boxes.extend(hull.wheels.iter().enumerate().filter(|(index, _)| is_disc(*index)).map(|(_, wheel)| {
        let at = [0, 1, 2].map(|i| f64::from(wheel.centre[i]) - hull.centre[i]);
        let axle = Vector::new(wheel.axle[0].into(), wheel.axle[1].into(), wheel.axle[2].into());
        (
            Pose::from_parts(Vector::new(at[0], at[1], at[2]), Rotation::from_rotation_arc(Vector::Y, axle.normalize())),
            SharedShape::cylinder(f64::from(wheel.width) / 2.0, f64::from(wheel.radius)),
        )
    }));
    (boxes, size)
}

/// The balls of the cores a piece's compound has under Bullet, from the
/// piece's centre ([`Space::add_piece`]).
fn piece_cores(hull: &Hull, wheels: Wheels) -> Vec<([f64; 3], f64)> {
    match wheels {
        Wheels::Cores(cores) | Wheels::Mixed { cores, .. } => cores.iter().map(|core| ([0, 1, 2].map(|i| f64::from(core.centre[i]) - hull.centre[i]), f64::from(core.radius))).collect(),
        Wheels::Discs => Vec::new(),
    }
}

/// [`Wheels`] kept.
#[derive(Debug, Clone, PartialEq)]
enum WheelsKept {
    Discs,
    Cores(Vec<Core>),
    Mixed(Vec<usize>, Vec<Core>),
}

impl WheelsKept {
    fn of(wheels: Wheels) -> WheelsKept {
        match wheels {
            Wheels::Discs => WheelsKept::Discs,
            Wheels::Cores(cores) => WheelsKept::Cores(cores.to_vec()),
            Wheels::Mixed { discs, cores } => WheelsKept::Mixed(discs.to_vec(), cores.to_vec()),
        }
    }

    fn is(&self, wheels: Wheels) -> bool {
        match (self, wheels) {
            (WheelsKept::Discs, Wheels::Discs) => true,
            (WheelsKept::Cores(kept), Wheels::Cores(cores)) => kept[..] == *cores,
            (WheelsKept::Mixed(kept_discs, kept_cores), Wheels::Mixed { discs, cores }) => kept_discs[..] == *discs && kept_cores[..] == *cores,
            _ => false,
        }
    }
}

/// The shapes of one piece of a vehicle - the children of its compound,
/// and under Bullet the `btCompoundShape` with its children and their
/// polyhedral features - made ahead, on the thread that reads the vehicle,
/// so that the tick that puts the piece into the world only adds the body
/// (`perf_plan.md` 6). They are what [`Space::add_piece`] would make of the
/// same hull and wheels, made the same way in the same order: it takes
/// them only for that hull and those wheels, and the compound only once
/// (a piece put into the world again makes its own).
pub struct PieceShapes {
    /// The hull they were made of (its address: the hull is shared, not
    /// copied, by what holds both) and for what wheels.
    hull: usize,
    wheels: WheelsKept,
    boxes: Vec<(Pose, SharedShape)>,
    size: [f64; 3],
    compound: std::sync::Mutex<Option<Made>>,
}

impl std::fmt::Debug for PieceShapes {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "PieceShapes({} children)", self.boxes.len())
    }
}

impl PieceShapes {
    /// The shapes of a piece of this hull with these wheels in the world;
    /// the compound too when Bullet steps the world ([`backend`]).
    pub fn of(hull: &Hull, wheels: Wheels) -> PieceShapes {
        let (boxes, size) = piece_shapes(hull, wheels);
        #[cfg(feature = "bullet")]
        let compound = (backend() == Backend::Bullet).then(|| bullet::compound(&boxes, &piece_cores(hull, wheels)));
        #[cfg(not(feature = "bullet"))]
        let compound = None;
        PieceShapes { hull: hull as *const Hull as usize, wheels: WheelsKept::of(wheels), boxes, size, compound: std::sync::Mutex::new(compound) }
    }

    fn fits(&self, hull: &Hull, wheels: Wheels) -> bool {
        self.hull == hull as *const Hull as usize && self.wheels.is(wheels)
    }

    /// The compound, once.
    fn take_compound(&self) -> Option<Made> {
        self.compound.lock().ok()?.take()
    }
}

/// The ball inside a ray-cast wheel.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Core {
    /// Where the hub is, in metres from the origin of the vehicle's grid.
    pub centre: [f32; 3],
    pub radius: f32,
}

/// How the original makes that ball: `0.65` of the wheel's radius
/// (0x1409AD660), with a friction of `0.001`.
pub const CORE_RADIUS: f64 = 0.65;
const CORE_FRICTION: f64 = 0.001;
/// Marks the collider of such a ball: rays pass through it, as the
/// original's wheel rays pass through every wheel's ball.
const CORE: u128 = 0x41;

/// Whether a force rouses a body that has come to rest.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wake {
    /// It acts on a body that moves and is lost on one that rests.
    Never,
    /// The original's `set_impulse_threshold` (`sub_1400F8460`): a body at
    /// rest is roused only when the force has changed since the body last
    /// moved - when the square of the change, over the body's mass, is
    /// more than 0.7. So a vehicle that stands on its springs stays at
    /// rest, and wakes when a wheel begins to pull.
    OnChange,
    /// It rouses a body at rest, and keeps one from coming to rest.
    Always,
}

/// The square of the change of acceleration that rouses a body.
const WAKE_CHANGE: f64 = 0.7;

/// Every how many steps the water, or without any the wind, on a body at rest
/// is looked at, for whether it rouses it: the original does it every tick.
const REST_LOOK_WET: u32 = 8;
const REST_LOOK_DRY: u32 = 32;

/// The forces pushed on one body for the step that follows.
struct Pushed {
    handle: RigidBodyHandle,
    force: Vector,
    torque: Vector,
    /// The sum of those that wake on change, and what it was when the
    /// body last moved.
    changing: Vector,
    last: Vector,
    always: bool,
    /// Whether anything was pushed since the last step.
    used: bool,
    /// The pushes last made stand until the next one: that none is made
    /// is not their end ([`Space::hold`]).
    held: bool,
    /// Whether the last step's pushes were put on a body the water's pass
    /// does not clear (not a vehicle's piece: a part's ball, door or ski, a
    /// loose object): the library keeps a body's forces until they are
    /// taken off, so they are taken off before the next step's.
    applied: bool,
}

/// What a ray met.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RayHit {
    /// Metres along the ray.
    pub distance: f64,
    /// Out of what was hit, of length one.
    pub normal: [f64; 3],
    /// The vehicle that was hit; `None` for the ground.
    pub body: Option<BodyId>,
}

/// One hit of [`Space::ray_all`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AllHit {
    /// The body hit; `None` for the ground. A wheel's or a Mag-All's ghost
    /// is told as the vehicle's body whose owner record it has.
    pub body: Option<BodyId>,
    /// Whether it is the ground (tiles, the sea floor, ground objects).
    pub ground: bool,
    /// The compound child hit, -1 for none.
    pub child: i32,
    pub fraction: f64,
    pub point: [f64; 3],
    pub normal: [f64; 3],
}

/// The strongest contact point of a pair of things in one sub-step, when
/// its impulse was above 500 N s (`sub_1404F70F0`): what collision damage
/// is worked out from ([`Space::hard_contacts`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HardContact {
    /// The two sides; `None` for the ground or the sea floor.
    pub bodies: [Option<BodyId>; 2],
    /// Which sub-step of the tick, from 0.
    pub step: u32,
    /// N s.
    pub impulse: f64,
    /// The point on the first side moved 0.05 m along the normal into
    /// each side, in that side's frame (from its origin, the point
    /// [`Space::motion`]'s `hull_centre` names).
    pub local: [[f64; 3]; 2],
    /// Each side's inverse mass: 0 for what does not move.
    pub inverse_mass: [f64; 2],
}

/// A body's place and motion about its centre of mass.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame {
    /// The centre of mass, in the world.
    pub centre: [f64; 3],
    /// x, y, z, w.
    pub rotation: [f32; 4],
    /// Metres a second.
    pub velocity: [f64; 3],
    /// Radians a second, about the world's axes.
    pub spin: [f64; 3],
    /// In kilograms.
    pub mass: f64,
    pub asleep: bool,
}

/// Whether the pieces of one vehicle - those that joints join - touch each
/// other, as they do in the original. A switch for trying: here every
/// solid voxel is still a whole cube, slopes included, so pieces built to
/// pass each other closely may stand in each other from the start. (A
/// player's vehicle of 39 bodies that flies to pieces on a flat floor does
/// so with this off as well: that is not its cause.)
/// Looked at in every step.
/// Whether [`Space::push`] keeps a log of what it is given (for prints).
#[doc(hidden)]
pub static PUSH_LOG: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

pub static SET_COLLIDES: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(true);

/// Keeps the pieces of one vehicle from touching each other.
struct OneVehicle<'a>(&'a HashMap<RigidBodyHandle, u32>);

impl PhysicsHooks for OneVehicle<'_> {
    fn filter_contact_pair(&self, context: &PairFilterContext) -> Option<SolverFlags> {
        let same = match (context.rigid_body1, context.rigid_body2) {
            (Some(a), Some(b)) => matches!((self.0.get(&a), self.0.get(&b)), (Some(x), Some(y)) if x == y),
            _ => false,
        };
        (!same || SET_COLLIDES.load(std::sync::atomic::Ordering::Relaxed)).then(SolverFlags::default)
    }

    /// Bullet's linear slop ([`CONTACT_SLOP`]): every contact is taken
    /// for that much further apart than it is. And the original's
    /// contact-added callback for the tile meshes ([`GROUND_FRONT`]).
    fn modify_solver_contacts(&self, context: &mut ContactModificationContext) {
        let ContactModificationContext { colliders, collider1, collider2, contacts, .. } = context;
        let ModifiableContacts::Rigid(manifold) = contacts else { return };
        // The slop for the pairs it was always given to: those with a
        // vehicle's collider (the tile meshes ask for this hook only for
        // the turn below; the parts' bodies do not ask for it).
        let asks = |handle: ColliderHandle| {
            colliders.get(handle).is_some_and(|c| c.user_data != GROUND_FRONT && c.active_hooks().contains(ActiveHooks::MODIFY_SOLVER_CONTACTS))
        };
        if CONTACT_SLOP > 0.0 && (asks(*collider1) || asks(*collider2)) {
            for contact in manifold.solver_contacts.iter_mut() {
                contact.dist += CONTACT_SLOP;
            }
        }
        let front = |handle: ColliderHandle| colliders.get(handle).filter(|c| c.user_data == GROUND_FRONT);
        let (mesh, first) = match (front(*collider1), front(*collider2)) {
            (Some(mesh), _) => (mesh, true),
            (None, Some(mesh)) => (mesh, false),
            (None, None) => return,
        };
        let Some(triangles) = mesh.shape().as_trimesh() else { return };
        let index = if first { manifold.manifold.subshape1 } else { manifold.manifold.subshape2 };
        if index as usize >= triangles.num_triangles() {
            return;
        }
        let t = triangles.triangle(index);
        let face = (mesh.position().rotation * (t.b - t.a).cross(t.c - t.a)).normalize_or_zero();
        // Bullet's `normalWorldOnB` points out of the triangle (the second
        // object) toward the body: ours is the first collider's.
        let out = if first { *manifold.normal } else { -*manifold.normal };
        let along = out.dot(face);
        if face != Vector::ZERO && along <= 0.0 {
            let turned = out - face * (2.0 * along);
            *manifold.normal = if first { turned } else { -turned };
        }
    }
}

/// Marks the colliders of tile meshes: the original's contact-added
/// callback (`sub_1400F3F20`, `gContactAddedCallback`, reached for objects
/// with `CF_CUSTOM_MATERIAL_CALLBACK`, which only the tile meshes have -
/// flags 0x28 from `sub_1400F0940`) turns every contact normal that points
/// against the triangle's face, `(v1 - v0) x (v2 - v0)`, to its front by
/// reflecting it about the triangle's plane, and changes nothing else:
/// no distance, no friction, and no `btAdjustInternalEdgeContacts` (the
/// triangle info map it builds is never used; `read_collisions.md` 2.1,
/// 6). A body sunk into a face is pushed up through it. The sea floor and
/// the tiles' "physics objects" have their flags overwritten to 1 and get
/// no such turn ([`Space::add_ground_plain`]).
const GROUND_FRONT: u128 = 0x46;

/// The original's `m_linearSlop` (0.05, set by `sub_1400F4150`;
/// `bullet_solver.md`, E.5): an overlap of up to this much is never
/// pushed out, so what rests on something sits that far into it. Made by
/// moving every contact this much apart for the solver. UNVERIFIED that
/// the library's speculative contacts then rest as deep as Bullet's.
pub const CONTACT_SLOP: f64 = 0.05;
/// What the vehicles' colliders ask of [`OneVehicle`].
const VEHICLE_HOOKS: ActiveHooks = ActiveHooks::FILTER_CONTACT_PAIRS.union(ActiveHooks::MODIFY_SOLVER_CONTACTS);

/// The simulated world.
pub struct Space {
    /// The shadow bodies (under Bullet) or the world itself (under rapier),
    /// held while a step is in the air ([`flight`]).
    world: flight::Held<PhysicsWorld>,
    floating: HashMap<RigidBodyHandle, Floating>,
    /// Every vehicle body, the fixed ones too, for who carries whom.
    holds: HashMap<RigidBodyHandle, Hold>,
    /// How many steps were made, for which bodies at rest are looked at.
    steps: u32,
    /// What was pushed on bodies since the last step; a body's place in
    /// this list, plus one, is its `user_data`.
    pushed: Vec<Pushed>,
    /// Places in `pushed` whose body is gone.
    free: Vec<usize>,
    /// How long the last step took: the water, then the rest.
    spent: [std::time::Duration; 2],
    /// The sea's waves ([`Space::set_sea`]); without, the sea is flat at 0.
    sea: Option<Ocean>,
    /// [`SKIN_FORCES`] for this world.
    skin_forces: bool,
    /// Every push since last taken, while [`PUSH_LOG`] is on (for prints).
    push_log: std::sync::Mutex<Vec<(BodyId, [f64; 3], [f64; 3])>>,
    /// The weather's wind at sea level, m/s (x, z): what the faces' air
    /// takes off a body's speed, thinned with height (`body+5248`).
    wind: [f32; 2],
    /// The weather while it has tornadoes ([`Space::set_tornadoes`]).
    storms: Option<crate::weather::Weather>,
    /// The game's weather as the world step finds it, when the world has
    /// one ([`Space::set_weather`]): each body's wind is then sampled at
    /// the body, and `wind` and `storms` are not used.
    weather: Option<crate::weather::Weather>,
    /// Which vehicle a piece is of: the pieces that joints join are one,
    /// and do not touch each other ([`SET_COLLIDES`]).
    sets: HashMap<RigidBodyHandle, u32>,
    next_set: u32,
    /// The world in Bullet when Bullet steps this space ([`backend`]); the
    /// library's bodies are then its shadow.
    bullet: Option<Box<Side>>,
    /// The scene's own static box at the origin (`PS+480`), made when a
    /// joint to the world is first wanted ([`Space::world_anchor`]).
    anchor: Option<BodyId>,
    /// The ropes ([`Space::add_soft_rope`]), by their number.
    ropes: Vec<Option<parts::SoftRope>>,
}

impl Default for Space {
    fn default() -> Self {
        Space::new()
    }
}

impl std::fmt::Debug for Space {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Space with {} vehicle(s) and {} collider(s)", self.floating.len(), self.world.colliders.len())
    }
}

/// How far from the middle of the world [`Space::dry`] answers: the map of
/// the waves' heights ends at 128 km and is extrapolated beyond
/// ([`crate::waves::WaveScale::at`]).
const DRY_WITHIN: f64 = 120_000.0;

impl Space {
    /// What the world's contacts pushed a body with in the last step, for
    /// tests and prints: for each collider of it that touches something,
    /// whether it is a wheel's core, whether what it touches is a body
    /// (else the ground or the sea floor), and the impulse along the
    /// contact normals summed, in the world (N s), and the deepest point of
    /// the contact, in the body's frame from its centre of mass (the
    /// collider's own rotation left out).
    /// What the skin of each original body of a rigid body felt in the last
    /// step: its centre of mass in the grid, the force and the moment about
    /// that centre, in the world. For prints.
    #[doc(hidden)]
    pub fn skin_felt(&self, body: BodyId) -> Vec<([f64; 3], [f64; 3], [f64; 3])> {
        self.floating.get(&body.0).map_or_else(Vec::new, |f| f.bodies.iter().map(|w| (w.centre, w.felt[0], w.felt[1])).collect())
    }

    /// The pushes made since last asked, while [`PUSH_LOG`] is on: body,
    /// force and place in the world. For prints.
    #[doc(hidden)]
    pub fn take_push_log(&self) -> Vec<(BodyId, [f64; 3], [f64; 3])> {
        self.push_log.lock().map(|mut l| std::mem::take(&mut *l)).unwrap_or_default()
    }

    /// A body's linear and angular damping as the world holds them (the
    /// library's per-second rates). For prints.
    #[doc(hidden)]
    pub fn damping_of(&self, body: BodyId) -> Option<(f64, f64)> {
        self.world.bodies.get(body.0).map(|r| (r.linear_damping(), r.angular_damping()))
    }

    /// For prints: a hinge's motor in Bullet (on, target, bound), its axis
    /// in the world and the relative spin about it.
    #[doc(hidden)]
    pub fn motor_state(&self, joint: JointId) -> Option<[f64; 7]> {
        self.bullet_motor_state(joint.0)
    }

    /// What a body's contacts gave it over the last step's sub-steps under
    /// Bullet: the summed impulse (N s) and its moment about the world's
    /// origin. For prints.
    #[doc(hidden)]
    pub fn contact_sum(&self, body: BodyId) -> Option<([f64; 3], [f64; 3])> {
        self.bullet_contact_sum(body)
    }

    /// Whether Bullet keeps [`Space::contact_sum`]'s sums (off unless asked).
    #[doc(hidden)]
    pub fn sum_contacts(on: bool) {
        #[cfg(feature = "bullet")]
        sw_bullet::World::set_sum_contacts(on);
        let _ = on;
    }

    /// Every contact point of a body in the last step under Bullet: the
    /// point on it in the world, the impulse on it (N s, world) and whether
    /// the other side's body (none for the ground). For prints.
    #[doc(hidden)]
    pub fn contact_forces(&self, body: BodyId) -> Vec<([f64; 3], [f64; 3], Option<BodyId>)> {
        self.bullet_contact_forces(body)
    }

    pub fn touching(&self, body: BodyId) -> Vec<(bool, bool, [f64; 3], [f64; 3])> {
        if self.bullet.is_some() {
            return self.bullet_touching(body);
        }
        let Some(rigid) = self.world.bodies.get(body.0) else { return Vec::new() };
        let mut out = Vec::new();
        for &handle in rigid.colliders() {
            let core = self.world.colliders.get(handle).is_some_and(|c| c.user_data == CORE);
            for pair in self.world.contact_pairs_with(handle).filter(|p| p.has_any_active_contact()) {
                let (other, sign) = if pair.collider1 == handle { (pair.collider2, 1.0) } else { (pair.collider1, -1.0) };
                let other_body = self.world.colliders.get(other).is_some_and(|c| c.parent().is_some());
                let i = pair.total_impulse() * sign;
                // From the collider's frame into the body's.
                let offset = self.world.colliders.get(handle).and_then(|c| c.position_wrt_parent()).map(|p| p.translation);
                let at = pair.find_deepest_contact().map_or([0.0; 3], |(_, c)| {
                    let p = if sign > 0.0 { c.local_p1 } else { c.local_p2 };
                    let o = offset.map_or([0.0; 3], |o| [o.x, o.y, o.z]);
                    [p.x + o[0], p.y + o[1], p.z + o[2]]
                });
                out.push((core, other_body, [i.x, i.y, i.z], at));
            }
        }
        out
    }

    /// An empty world: the sea and its floor.
    pub fn new() -> Space {
        let mut world = PhysicsWorld::default();
        world.gravity = Vector::new(0.0, -f64::from(crate::constants::get().gravity), 0.0);
        world.integration_parameters.dt = STEP;
        // One friction row for each contact point, as Bullet has, not one
        // pair for a whole manifold (`bullet_solver.md`, F row 11): the
        // nearer model. Bullet's single direction is not reproduced.
        world.integration_parameters.friction_model = FrictionModel::Coulomb;
        // Overlaps taken out at Bullet's rate and leaving no speed
        // ([`contact_softness`]), between bodies and against the ground.
        world.integration_parameters.contact_softness = contact_softness();
        world.integration_parameters.static_contact_softness = contact_softness();
        world.integration_parameters.normalized_max_corrective_velocity = f64::MAX;
        let floor = ColliderBuilder::new(SharedShape::halfspace(Vector::Y))
            .translation(Vector::new(0.0, SEA_FLOOR, 0.0))
            .friction(FRICTION)
            .friction_combine_rule(CoefficientCombineRule::Multiply);
        world.insert_collider(floor, None);
        let flight = flight::Flight::new();
        let bullet = Side::chosen(&flight);
        Space { world: flight::Held::new(world, flight), floating: HashMap::default(), holds: HashMap::default(), steps: 0, pushed: Vec::new(), free: Vec::new(), spent: Default::default(), sea: None, sets: HashMap::default(), next_set: 0, skin_forces: SKIN_FORCES, push_log: Default::default(), wind: [0.0; 2], storms: None, weather: None, bullet, anchor: None, ropes: Vec::new() }
    }

    /// Adds ground of a tile's meshes: triangles, three corners each, in
    /// the world, their front the side `(b - a) x (c - a)` points to (as
    /// [`crate::ground::phys_triangles`] hands them). A contact against a
    /// triangle is turned to its front ([`GROUND_FRONT`]). Returns how
    /// many triangles were taken.
    pub fn add_ground(&mut self, corners: &[[f64; 3]]) -> usize {
        self.add_ground_object(corners, None, true, FRICTION)
    }

    /// Adds ground whose contacts are taken as they come, from either
    /// side: the sea floor's patches and the tiles' "physics objects"
    /// (`set_collision_flags(1)`, `read_collisions.md` 6).
    pub fn add_ground_plain(&mut self, corners: &[[f64; 3]]) -> usize {
        self.add_ground_object(corners, None, false, FRICTION)
    }

    /// Adds ground as the original makes each kind of it: its contacts
    /// turned to the triangles' front or not (`front`, the contact callback
    /// of flags 0x28), its friction, one object with a frame of its own
    /// (none: the identity at the world's origin). The tiles' meshes and
    /// objects and the sea floor are all taken as they come in the original
    /// ([`crate::ground::MESH_FRICTION`]).
    pub fn add_ground_as(&mut self, corners: &[[f64; 3]], frame: Option<([f64; 3], [[f64; 3]; 3])>, front: bool, friction: f64) -> usize {
        self.add_ground_object(corners, frame, front, friction)
    }

    /// A tile's collision mesh as the original makes it under Bullet: one
    /// object per sub-mesh (`sub_1401C2420`), its triangles in the mesh's own
    /// frame as the file has them and the object put at `frame`
    /// (`set_transform`), so that each BVH, and the order the triangles are
    /// met in, is the original's. `corners` are all of them in the world
    /// (rapier's one mesh). Contacts are taken as they come (flags 1).
    /// Returns how many triangles were taken. It is [`GroundMade::meshes`]
    /// (which may be made on another thread) and [`Space::add_ground_made`].
    pub fn add_ground_meshes(&mut self, corners: &[[f64; 3]], sub_meshes: &[Vec<[f64; 3]>], frame: ([f64; 3], [[f64; 3]; 3]), friction: f64) -> usize {
        let made = GroundMade::meshes(corners, sub_meshes, frame, friction, self.is_bullet());
        self.add_ground_made(made)
    }

    /// [`Space::add_ground`] or [`Space::add_ground_plain`] (`front`), the
    /// object given a frame ([`Space::add_ground_at`]; none: the identity at
    /// the world's origin) and its friction: [`GroundMade::object`] and
    /// [`Space::add_ground_made`].
    fn add_ground_object(&mut self, corners: &[[f64; 3]], frame: Option<([f64; 3], [[f64; 3]; 3])>, front: bool, friction: f64) -> usize {
        let made = GroundMade::object(corners, frame, front, friction, self.is_bullet());
        self.add_ground_made(made)
    }

    /// Puts a vehicle into the world, the origin of its grid at `position`,
    /// turned by `rotation` (x, y, z, w). `fixed` is for a vehicle that
    /// stays where it is whatever happens.
    pub fn add_vehicle(&mut self, hull: &Hull, position: [f64; 3], rotation: [f32; 4], fixed: bool) -> BodyId {
        self.add_vehicle_with(hull, position, rotation, fixed, Wheels::Discs)
    }

    /// As [`Space::add_vehicle`], saying what the vehicle's wheels are to
    /// be in the world.
    pub fn add_vehicle_with(&mut self, hull: &Hull, position: [f64; 3], rotation: [f32; 4], fixed: bool, wheels: Wheels) -> BodyId {
        let whole = Weight { mass: hull.mass, gravity: 1.0, iterations: 0 };
        self.add_piece(hull, position, rotation, fixed, wheels, whole)
    }

    /// One rigid body of a vehicle whose bodies move each on their own
    /// (see [`crate::joint::Assembly`]): `hull` is the piece's, and its
    /// origin is that of the grid all of the vehicle's bodies share; the
    /// piece weighs and floats as `weight` says.
    pub fn add_piece(&mut self, hull: &Hull, position: [f64; 3], rotation: [f32; 4], fixed: bool, wheels: Wheels, weight: Weight) -> BodyId {
        self.add_piece_ahead(hull, position, rotation, fixed, wheels, weight, None)
    }

    /// [`Space::add_vehicle_with`], with the shapes made ahead for it.
    pub fn add_vehicle_ahead(&mut self, hull: &Hull, position: [f64; 3], rotation: [f32; 4], fixed: bool, wheels: Wheels, ahead: Option<&PieceShapes>) -> BodyId {
        let whole = Weight { mass: hull.mass, gravity: 1.0, iterations: 0 };
        self.add_piece_ahead(hull, position, rotation, fixed, wheels, whole, ahead)
    }

    /// [`Space::add_piece`], with the shapes made ahead for it
    /// ([`PieceShapes`]; those made for another hull or other wheels are
    /// not taken).
    #[allow(clippy::too_many_arguments)]
    pub fn add_piece_ahead(&mut self, hull: &Hull, position: [f64; 3], rotation: [f32; 4], fixed: bool, wheels: Wheels, weight: Weight, ahead: Option<&PieceShapes>) -> BodyId {
        // Its bodies by the rule that gave it its weight, for their water.
        let scale = if weight.gravity > 0.0 { 1.0 / weight.gravity } else { 1.0 };
        let bodies = body_weights(&hull.waters.iter().map(|w| w.mass).collect::<Vec<_>>(), scale, weight.mass);
        self.add_piece_with(hull, position, rotation, fixed, wheels, weight, &bodies, ahead)
    }

    /// [`Space::add_piece`], with each of the hull's bodies' mass and
    /// gravity after the mass-ratio rule (in the order of
    /// [`Hull::waters`]).
    #[allow(clippy::too_many_arguments)]
    fn add_piece_with(&mut self, hull: &Hull, position: [f64; 3], rotation: [f32; 4], fixed: bool, wheels: Wheels, weight: Weight, bodies: &[(f64, f64)], ahead: Option<&PieceShapes>) -> BodyId {
        let [cx, cy, cz] = hull.centre;
        let turn = Rotation::from_xyzw(rotation[0].into(), rotation[1].into(), rotation[2].into(), rotation[3].into()).normalize();
        let centre = Vector::new(position[0], position[1], position[2]) + turn * Vector::new(cx, cy, cz);
        // The regions' shapes, made ahead on the reading thread when they
        // were made for this hull and these wheels ([`PieceShapes`]), else here.
        let shaping = crate::prof::zone(crate::prof::Zone::PieceShapes);
        let ahead = ahead.filter(|a| a.fits(hull, wheels));
        let (mut boxes, size) = match ahead {
            Some(a) => (a.boxes.clone(), a.size),
            None => piece_shapes(hull, wheels),
        };
        let made = ahead.and_then(PieceShapes::take_compound);
        let mass = weight.mass;
        let inertia = Vector::new(
            mass / 12.0 * (size[1] * size[1] + size[2] * size[2]),
            mass / 12.0 * (size[0] * size[0] + size[2] * size[2]),
            mass / 12.0 * (size[0] * size[0] + size[1] * size[1]),
        );
        let mut body = if fixed { RigidBodyBuilder::fixed() } else { RigidBodyBuilder::dynamic() }
            .pose(Pose::from_parts(centre, turn))
            .additional_mass_properties(MassProperties::new(Vector::ZERO, mass, inertia));
        if weight.gravity != 1.0 {
            body = body.gravity_scale(weight.gravity);
        }
        if weight.iterations > 0 {
            body = body.additional_solver_iterations(weight.iterations).additional_pgs_iterations(ASSEMBLY_PGS_ITERATIONS);
        }
        drop(shaping);
        let rapier = crate::prof::zone(crate::prof::Zone::PieceRapier);
        let children = if self.bullet.is_some() { boxes.clone() } else { Vec::new() };
        // Rapier wants a child in a compound: a body with none (above) gets
        // a speck that meets nothing.
        let sensor = boxes.is_empty();
        if sensor {
            boxes.push((Pose::from_translation(Vector::ZERO), SharedShape::ball(1e-3)));
        }
        let shape = ColliderBuilder::compound(boxes)
            .sensor(sensor)
            .active_hooks(VEHICLE_HOOKS)
            .density(0.0)
            .friction(f64::from(crate::constants::get().vehicle_friction))
            .friction_combine_rule(CoefficientCombineRule::Multiply);
        let (handle, _) = self.world.insert(body, shape);
        if let Wheels::Cores(cores) | Wheels::Mixed { cores, .. } = wheels {
            for core in cores {
                let at = [0, 1, 2].map(|i| f64::from(core.centre[i]) - hull.centre[i]);
                let ball = ColliderBuilder::ball(f64::from(core.radius))
                    .active_hooks(VEHICLE_HOOKS)
                    .translation(Vector::new(at[0], at[1], at[2]))
                    .density(0.0)
                    .friction(CORE_FRICTION)
                    .friction_combine_rule(CoefficientCombineRule::Multiply)
                    .user_data(CORE);
                self.world.insert_collider(ball, Some(handle));
            }
        }
        drop(rapier);
        let _bullet = crate::prof::zone(crate::prof::Zone::PieceBullet);
        if self.bullet.is_some() {
            let cores = piece_cores(hull, wheels);
            self.bullet_piece(handle, &children, &cores, mass, [inertia.x, inertia.y, inertia.z], fixed, made);
        }
        self.body_seen(handle);
        if !fixed {
            // Each body's cells displace water as heavy as it is for that
            // body: the original's `k` comes from the body's own mass, the
            // one the mass-ratio rule gave it (`B+2376 = obj+8`), and its
            // lift is scaled by the body's gravity (`B+2380 * rho * V / k`;
            // `read_volumes_fluids.md` 2.1).
            let carried = hull.carried.iter().map(|(at, newtons)| ([0, 1, 2].map(|i| f64::from(at[i]) - hull.centre[i]), f64::from(*newtons))).collect();
            let wets = hull.waters.iter().zip(bodies).map(|(water, (mass, gravity))| Wet::of(water, *mass, *gravity)).collect();
            self.floating.insert(handle, Floating { centre: hull.centre, gravity: weight.gravity, flying: AIR_FOR_EVERY_BODY, carried, last: Vector::ZERO, wetted: false, bodies: wets });
        }
        self.holds.insert(handle, Hold { centre: hull.centre, bodies: hull.waters.iter().map(Cargo::of).collect() });
        BodyId(handle)
    }

    /// What the tanks of a body hold now, as [`Hull::carried`] has it at
    /// the spawn: where in the vehicle's grid, and how many newtons down at
    /// sea level (`crate::fluid::net::Fluids::weights`).
    pub fn set_carried(&mut self, body: BodyId, carried: &[([f32; 3], f32)]) {
        if let Some(floating) = self.floating.get_mut(&body.0) {
            let centre = floating.centre;
            floating.carried.clear();
            floating.carried.extend(carried.iter().map(|(at, newtons)| ([0, 1, 2].map(|i| f64::from(at[i]) - centre[i]), f64::from(*newtons))));
        }
    }

    /// Takes a vehicle out of the world.
    /// Before many bodies are removed: Bullet looks for the pairs of each
    /// among all there are.
    pub fn forget_pairs(&mut self, bodies: &[BodyId]) {
        self.bullet_forget_pairs(bodies);
    }

    pub fn remove(&mut self, body: BodyId) {
        if self.bullet.is_some() {
            self.bullet_remove(body.0);
        }
        self.floating.remove(&body.0);
        self.holds.remove(&body.0);
        self.sets.remove(&body.0);
        if let Some(removed) = self.world.remove_body(body.0) {
            if let Some(place) = (removed.user_data as usize).checked_sub(1) {
                self.pushed[place].used = false;
                self.pushed[place].applied = false;
                self.pushed[place].last = Vector::ZERO;
                self.free.push(place);
            }
        }
    }

    /// A body's place and motion. `None` for one that is not in the
    /// world.
    /// A body's mass and inertia diagonal as Bullet holds them, under
    /// Bullet (diagnostics).
    pub fn bullet_inertia(&self, body: BodyId) -> Option<(f64, [f64; 3])> {
        self.bullet_mass(body)
    }

    pub fn frame(&self, body: BodyId) -> Option<Frame> {
        let rigid = self.world.bodies.get(body.0)?;
        let (at, turn, v, w) = (rigid.translation(), *rigid.rotation(), rigid.linvel(), rigid.angvel());
        Some(Frame {
            centre: [at.x, at.y, at.z],
            rotation: [turn.x as f32, turn.y as f32, turn.z as f32, turn.w as f32],
            velocity: [v.x, v.y, v.z],
            spin: [w.x, w.y, w.z],
            mass: rigid.mass(),
            asleep: rigid.is_sleeping(),
        })
    }

    /// Its double-precision translation and quaternion, before the
    /// `f32` rotation of [`Space::frame`] is made. This lets component
    /// step-A world points use double arithmetic as the original does.
    pub fn pose64(&self, body: BodyId) -> Option<([f64; 3], [f64; 4])> {
        let rigid = self.world.bodies.get(body.0)?;
        let at = rigid.translation();
        let turn = rigid.rotation();
        Some(([at.x, at.y, at.z], [turn.x, turn.y, turn.z, turn.w]))
    }

    /// How fast a body moves at a place in the world, its turning counted
    /// in.
    pub fn velocity_at(&self, body: BodyId, point: [f64; 3]) -> Option<[f64; 3]> {
        let v = self.world.bodies.get(body.0)?.velocity_at_point(Vector::new(point[0], point[1], point[2]));
        Some([v.x, v.y, v.z])
    }

    /// Where a body's centre of mass is, in the world: the point a push
    /// turns nothing about ([`Space::push`]).
    pub fn mass_centre(&self, body: BodyId) -> Option<[f64; 3]> {
        let c = self.world.bodies.get(body.0)?.center_of_mass();
        Some([c.x, c.y, c.z])
    }

    /// What a ray from `from` along `direction` meets first within
    /// `length` metres: the ground, or a vehicle. The balls inside
    /// ray-cast wheels are passed through, and so is all of the vehicle
    /// `skip`.
    ///
    /// The ray sees the world as it is now, what was added or moved since
    /// the last step too.
    pub fn cast_ray(&self, from: [f64; 3], direction: [f64; 3], length: f64, skip: Option<BodyId>) -> Option<RayHit> {
        if self.bullet.is_some() {
            return self.bullet_ray(from, direction, length, skip.as_slice());
        }
        let (start, along) = (Vector::new(from[0], from[1], from[2]), Vector::new(direction[0], direction[1], direction[2]));
        let size = along.length();
        if !(size > 0.0 && size.is_finite() && length > 0.0 && start.is_finite()) {
            return None;
        }
        let ray = Ray::new(start, along / size);
        let solid = |_: ColliderHandle, collider: &Collider| collider.user_data != CORE;
        let filter = QueryFilter { exclude_rigid_body: skip.map(|body| body.0), predicate: Some(&solid), ..QueryFilter::default() };
        let (collider, hit) = self.world.cast_ray_and_get_normal(&ray, length, true, filter)?;
        Some(RayHit {
            distance: hit.time_of_impact,
            normal: [hit.normal.x, hit.normal.y, hit.normal.z],
            body: self.world.colliders.get(collider).and_then(|c| c.parent()).map(BodyId),
        })
    }

    /// The box in the world that a body's solid parts take up, as
    /// (lowest, highest corner); the balls inside ray-cast wheels not
    /// counted.
    pub fn bounds(&self, body: BodyId) -> Option<([f64; 3], [f64; 3])> {
        if self.bullet.is_some() {
            return self.bullet_bounds(body);
        }
        let rigid = self.world.bodies.get(body.0)?;
        let mut bounds: Option<([f64; 3], [f64; 3])> = None;
        for handle in rigid.colliders() {
            let Some(collider) = self.world.colliders.get(*handle).filter(|c| c.user_data != CORE) else { continue };
            let b = collider.compute_aabb();
            let (low, high) = ([b.mins.x, b.mins.y, b.mins.z], [b.maxs.x, b.maxs.y, b.maxs.z]);
            bounds = Some(match bounds {
                Some((l, h)) => ([0, 1, 2].map(|i| l[i].min(low[i])), [0, 1, 2].map(|i| h[i].max(high[i]))),
                None => (low, high),
            });
        }
        bounds
    }

    /// Whether a body's [`Space::bounds`] go below `below` and above
    /// `above`: known without the box itself, which takes a walk through
    /// all the solid parts of a large body.
    pub fn reaches(&self, body: BodyId, below: f64, above: f64) -> Option<(bool, bool)> {
        if self.bullet.is_some() {
            return self.bullet_reaches(body, below, above);
        }
        self.bounds(body).map(|(low, high)| (low[1] < below, high[1] > above))
    }

    /// Whether a place is so high that no water, waves and all, comes
    /// within a metre under it: what asks only how wet it is there need not
    /// look the sea up.
    pub fn dry(&self, at: [f64; 3]) -> bool {
        at[1] > self.sea.as_ref().map_or(0.0, |sea| sea.highest()) + 1.0 && at[0].abs().max(at[2].abs()) < DRY_WITHIN
    }

    /// How high the water stands at a place: on the waves of the sea
    /// ([`Space::set_sea`], `sub_1401D2B30`), or at 0 when it has none.
    pub fn water_height(&self, x: f64, z: f64) -> f64 {
        self.sea.as_ref().map_or(0.0, |sea| sea.height(x, z))
    }

    /// The wind at sea level, m/s along x and z, for every body from the
    /// next step on: where the air moves to, `100 |v|` of event 138's
    /// vector (`read_water.md` 6). Each body takes it times the air's
    /// thickness at its frame's height and times what the shelter leaves of
    /// it ([`SHELTER`]), and none while it is carried.
    pub fn set_wind(&mut self, wind: [f32; 2]) {
        self.wind = wind;
    }

    /// The weather while it has tornadoes: each body's wind then has
    /// theirs added at the body's frame (what `sub_1401D81F0(.., 1)` gives
    /// there beyond the same sample without storms: the raised strength
    /// and their gusts, `sw_core::tornado`). `None` when there are none.
    pub fn set_tornadoes(&mut self, weather: Option<crate::weather::Weather>) {
        self.storms = weather;
    }

    /// The game's weather, for every body's wind from the next step on.
    /// The original samples it at the start of the world step, before the
    /// weather's own tick (`sub_1404F34E0` -> `sub_1403CBAE0`, then
    /// `sub_1401D71C0`), at each body: `sub_1401D81F0(W, out, pos, 1)`
    /// with `pos` the translation of the vehicle's matrix times the
    /// body's (`vehicle+400` x `body+712`, the body's frame, not its
    /// centre of mass), `out[5..7]` times `1 - shelter` into `body+5248`,
    /// 0 when the body is carried (`body+5224`). That one vector is what
    /// the faces' air ([`skin`]) and every part of the body (its 10th
    /// argument) take off the body's speed. So a ship at the base has the
    /// base's wind, not the one at the world's origin. While it is set,
    /// [`Space::set_wind`] and [`Space::set_tornadoes`] do not shape any
    /// body's wind. `None` goes back to that flat wind (the comparisons
    /// with recordings, which tell one wind for all).
    pub fn set_weather(&mut self, weather: Option<crate::weather::Weather>) {
        self.weather = weather;
    }

    /// The weather the bodies' wind is sampled of ([`Space::set_weather`]).
    pub fn weather(&self) -> Option<&crate::weather::Weather> {
        self.weather.as_ref()
    }

    /// The wind of a body whose frame is at `at` in the world (`body+5248`
    /// of a body that is not carried, [`Space::set_weather`]): `None`
    /// without a weather.
    pub fn body_wind(&self, at: [f64; 3]) -> Option<[f32; 3]> {
        self.weather.as_ref().map(|weather| body_wind(weather, at))
    }

    /// Whether the last step found the body carried in a closed
    /// compartment of another (`body+5216`, [`Space::step`]): every body of
    /// the original it is made of. Such a body has no wind.
    pub fn carried(&self, body: BodyId) -> bool {
        self.holds.get(&body.0).is_some_and(|hold| !hold.bodies.is_empty() && hold.bodies.iter().all(|b| b.within.is_some()))
    }

    /// The water that stands around the body by its own water's task
    /// (`B+1984`, `sub_1403EFF20`): none of its own for a fixed one and one
    /// the water does not act on (`B+2384` 0).
    pub fn waters(&self, body: BodyId) -> crate::drive::Waters {
        use crate::drive::Waters;
        if !self.floating.get(&body.0).is_some_and(|f| f.bodies.iter().any(|wet| wet.active)) {
            return Waters::Sea;
        }
        match self.holds.get(&body.0).and_then(|hold| hold.bodies.first()?.within) {
            Some(level) if self.carried(body) => Waters::Level(level.height),
            _ => Waters::Patch,
        }
    }

    /// Turns the original's forces on the hulls' faces on or off for this
    /// world ([`SKIN_FORCES`]).
    pub fn set_skin_forces(&mut self, on: bool) {
        self.skin_forces = on;
    }

    /// Whether this world is stepped by Bullet rather than rapier.
    pub fn is_bullet(&self) -> bool {
        self.bullet.is_some()
    }

    /// Whether the water and the air act on the hulls' faces ([`SKIN_FORCES`]).
    pub fn skin_forces(&self) -> bool {
        self.skin_forces
    }

    /// Gives the world its sea's waves, which it then floats every body on
    /// and answers [`Space::water_height`] with; `None` for a flat sea at
    /// 0. Whoever keeps the weather moves them on each tick
    /// ([`Space::sea_mut`], `Ocean::advance`), before the step.
    pub fn set_sea(&mut self, sea: Option<Ocean>) {
        self.sea = sea;
    }

    pub fn sea(&self) -> Option<&Ocean> {
        self.sea.as_ref()
    }

    pub fn sea_mut(&mut self) -> Option<&mut Ocean> {
        self.sea.as_mut()
    }

    /// Whether a place in the world is under water.
    pub fn under_water(&self, point: [f64; 3]) -> bool {
        point[1] < self.water_height(point[0], point[2])
    }

    /// A force on a body at a place in the world, for the step that
    /// follows and no longer: what the original's force commands do
    /// (`sub_1400F8460`, `sub_1400F82C0`; both end in Bullet's
    /// `applyForce`). Nothing for a body that is fixed or gone, and
    /// nothing for a force or a place that is no number: one such would
    /// be the end of the body it is put on.
    pub fn push(&mut self, body: BodyId, force: [f64; 3], at: [f64; 3], wake: Wake) {
        if PUSH_LOG.load(std::sync::atomic::Ordering::Relaxed) {
            if let Ok(mut log) = self.push_log.lock() {
                log.push((body, force, at));
            }
        }
        let Some(rigid) = self.world.bodies.get(body.0) else { return };
        let force = Vector::new(force[0], force[1], force[2]);
        let lever = Vector::new(at[0], at[1], at[2]) - rigid.center_of_mass();
        if !rigid.is_dynamic() || !force.is_finite() || !lever.is_finite() {
            return;
        }
        let place = match (rigid.user_data as usize).checked_sub(1) {
            Some(place) => place,
            None => {
                let fresh = Pushed {
                    handle: body.0,
                    force: Vector::ZERO,
                    torque: Vector::ZERO,
                    changing: Vector::ZERO,
                    last: Vector::ZERO,
                    always: false,
                    used: false,
                    held: false,
                    applied: false,
                };
                let place = match self.free.pop() {
                    Some(place) => {
                        self.pushed[place] = fresh;
                        place
                    }
                    None => {
                        self.pushed.push(fresh);
                        self.pushed.len() - 1
                    }
                };
                if let Some(rigid) = self.world.bodies.get_mut(body.0) {
                    rigid.user_data = place as u128 + 1;
                }
                place
            }
        };
        let pushed = &mut self.pushed[place];
        pushed.force += force;
        pushed.torque += lever.cross(force);
        match wake {
            Wake::Never => {}
            Wake::OnChange => pushed.changing += force,
            Wake::Always => pushed.always = true,
        }
        pushed.used = true;
        pushed.held = false;
    }

    /// Says that whoever pushes on a body goes on doing so as last time
    /// without saying it again, until the next push: for a vehicle at
    /// rest whose parts are not worked out while nothing changes. Without
    /// this, pushes that wake on change and are no longer made are taken
    /// to have ended, and rouse the body.
    pub fn hold(&mut self, body: BodyId) {
        let place = self.world.bodies.get(body.0).and_then(|rigid| (rigid.user_data as usize).checked_sub(1));
        if let Some(pushed) = place.and_then(|place| self.pushed.get_mut(place)) {
            pushed.held = true;
        }
    }

    /// Says that a body is of a vehicle that flies: from the next step on
    /// it gets what the original gives every body in the air
    /// (`reference/notes/flight.md`, 1.2 and 2.1; [`AIR_FOR_EVERY_BODY`]):
    /// its gravity set each step from its height and its speed sideways
    /// ([`air::gravity`]). Every body is damped ([`air::damping`]) whether
    /// it flies or not.
    pub fn set_flying(&mut self, body: BodyId, flying: bool) {
        if let Some(floating) = self.floating.get_mut(&body.0) {
            floating.flying = flying || AIR_FOR_EVERY_BODY;
        }
    }

    /// Puts a vehicle whose bodies move each on their own into the world:
    /// a rigid body for each piece of `assembly`, the joints between them,
    /// the origin of the grid they share at `position`, turned by
    /// `rotation`. `fixed` holds the piece of the first body where it is
    /// (a static vehicle's). `wheels` says for each piece what its wheels
    /// are, as [`Space::add_vehicle_with`] has it; discs where it says
    /// nothing. Returns the pieces' bodies, in the assembly's order, and
    /// its joints with the [`crate::joint::Pair`] each is for.
    pub fn add_assembly(&mut self, assembly: &Assembly, position: [f64; 3], rotation: [f32; 4], fixed: bool, wheels: &[Wheels]) -> Placed {
        self.add_assembly_ahead(assembly, position, rotation, fixed, wheels, &[])
    }

    /// [`Space::add_assembly`], with each piece's shapes made ahead
    /// (`ahead[i]` for piece `i`; [`PieceShapes`]).
    pub fn add_assembly_ahead(&mut self, assembly: &Assembly, position: [f64; 3], rotation: [f32; 4], fixed: bool, wheels: &[Wheels], ahead: &[Option<&PieceShapes>]) -> Placed {
        // Each body's mass and gravity, for its water, from the
        // mass-ratio rule the assembly applied over the pieces that joints
        // join (a vehicle of the original); a static vehicle's first body
        // weighs nothing.
        let mut set: Vec<usize> = (0..assembly.pieces.len()).collect();
        let root = |set: &[usize], mut at: usize| {
            while set[at] != at {
                at = set[at];
            }
            at
        };
        for link in &assembly.links {
            let (a, b) = (root(&set, link.pieces[0]), root(&set, link.pieces[1]));
            set[a.max(b)] = a.min(b);
        }
        let raw = |piece: &joint::Piece, water: &crate::hull::BodyWater| if fixed && piece.bodies.get(water.body) == Some(&0) { 0.0 } else { water.mass };
        let mut ratios: Vec<Vec<(f64, f64)>> = assembly.pieces.iter().map(|p| vec![(0.0, 1.0); p.hull.waters.len()]).collect();
        for first in 0..assembly.pieces.len() {
            if root(&set, first) != first {
                continue;
            }
            let members: Vec<(usize, usize)> = (0..assembly.pieces.len())
                .filter(|p| root(&set, *p) == first)
                .flat_map(|p| (0..assembly.pieces[p].hull.waters.len()).map(move |w| (p, w)))
                .collect();
            let masses: Vec<f64> = members.iter().map(|(p, w)| raw(&assembly.pieces[*p], &assembly.pieces[*p].hull.waters[*w])).collect();
            let heaviest = (0..assembly.pieces.len()).filter(|p| root(&set, *p) == first).max_by(|a, b| assembly.pieces[*a].mass.total_cmp(&assembly.pieces[*b].mass)).unwrap_or(first);
            let (top, gravity) = (assembly.pieces[heaviest].mass, assembly.pieces[heaviest].gravity);
            let scale = if gravity > 0.0 { 1.0 / gravity } else { 1.0 };
            for ((p, w), ratio) in members.iter().zip(body_weights(&masses, scale, top)) {
                ratios[*p][*w] = ratio;
            }
        }
        let pieces: Vec<BodyId> = assembly
            .pieces
            .iter()
            .enumerate()
            .map(|(index, piece)| {
                let weight = Weight { mass: piece.mass, gravity: piece.gravity, iterations: ASSEMBLY_ITERATIONS };
                let still = fixed && piece.bodies.contains(&0);
                self.add_piece_with(&piece.hull, position, rotation, still, wheels.get(index).copied().unwrap_or(Wheels::Discs), weight, &ratios[index], ahead.get(index).copied().flatten())
            })
            .collect();
        let joints = assembly
            .links
            .iter()
            .map(|link| {
                // At the spawn every piece is turned as the vehicle is: its
                // own directions are the grid's.
                let from = |piece: usize, origin: [f64; 3]| {
                    let centre = assembly.pieces[piece].hull.centre;
                    [0, 1, 2].map(|i| origin[i] - centre[i])
                };
                let spec = JointSpec {
                    slider: link.motion == joint::Motion::Slider,
                    origins: [from(link.pieces[0], link.frames[0].origin), from(link.pieces[1], link.frames[1].origin)],
                    axes: [link.frames[0].axes, link.frames[1].axes],
                    limits: link.limits,
                };
                let collide = joined_collide();
                let id = self.add_joint_meeting(pieces[link.pieces[0]], pieces[link.pieces[1]], &spec, collide);
                // The joints between the bodies of a vehicle correct as
                // slowly as Bullet's; those of the parts (wheels, doors)
                // stay as the library makes them: soft, a wheel on its
                // axle stops rolling.
                if SOFT_JOINTS {
                    if let Some(joint) = self.world.impulse_joints.get_mut(id.0, false) {
                        let _ = joint.data.set_softness(joint_softness());
                    }
                }
                (link.pair, id)
            })
            .collect();
        // The pieces that joints join are one vehicle.
        let mut set: Vec<usize> = (0..pieces.len()).collect();
        for link in &assembly.links {
            let root = |set: &[usize], mut at: usize| {
                while set[at] != at {
                    at = set[at];
                }
                at
            };
            let (a, b) = (root(&set, link.pieces[0]), root(&set, link.pieces[1]));
            set[a.max(b)] = a.min(b);
        }
        let first = self.next_set;
        self.next_set = self.next_set.wrapping_add(pieces.len() as u32);
        for (index, piece) in pieces.iter().enumerate() {
            let mut at = index;
            while set[at] != at {
                at = set[at];
            }
            self.sets.insert(piece.0, first.wrapping_add(at as u32));
        }
        Placed { pieces, joints }
    }

    /// Joins two bodies with a hinge or a slider, as the original joins a
    /// part's own body to the body it hangs on (`nocollide = 1`): the two
    /// do not meet. It starts with its motor off; see [`Space::drive_joint`].
    pub fn add_joint(&mut self, a: BodyId, b: BodyId, spec: &JointSpec) -> JointId {
        self.add_joint_meeting(a, b, spec, false)
    }

    /// As [`Space::add_joint`], saying whether the two bodies meet: a
    /// class-7 joint's do ([`JOINED_COLLIDE`]).
    ///
    /// The joint is one of the library's impulse joints, not one of its
    /// multibody joints: the bodies of a vehicle can be joined in rings
    /// (two pistons under one plate), which a multibody cannot hold, and
    /// impulse joints are what Bullet has, softness and all. What keeps a
    /// chain of them stiff is the mass-ratio rule
    /// ([`crate::joint::Assembly`]) and the extra solver iterations its
    /// pieces get ([`Weight::iterations`]).
    pub fn add_joint_meeting(&mut self, a: BodyId, b: BodyId, spec: &JointSpec, collide: bool) -> JointId {
        let v = |p: [f64; 3]| Vector::new(p[0], p[1], p[2]);
        // The library's joints turn about, and slide along, their X axis:
        // a hinge's Z axis becomes it, a slider's X axis stays.
        let rotation = |axes: [[f64; 3]; 3]| {
            let [x, y, z] = axes.map(v);
            let columns = if spec.slider { Matrix::from_cols(x, y, z) } else { Matrix::from_cols(z, x, y) };
            Rotation::from_mat3(&columns).normalize()
        };
        let (axis, locked, kind) = if spec.slider {
            (JointAxis::LinX, JointAxesMask::LOCKED_PRISMATIC_AXES, SLIDER)
        } else {
            (JointAxis::AngX, JointAxesMask::LOCKED_REVOLUTE_AXES, HINGE)
        };
        let mut joint = GenericJointBuilder::new(locked)
            .local_frame1(Pose::from_parts(v(spec.origins[0]), rotation(spec.axes[0])))
            .local_frame2(Pose::from_parts(v(spec.origins[1]), rotation(spec.axes[1])))
            .contacts_enabled(collide)
            .motor_velocity(axis, 0.0, MOTOR_FACTOR)
            .motor_max_force(axis, 0.0)
            .user_data(kind)
            .build();
        if let Some([low, high]) = spec.limits {
            let (low, high) = if spec.slider { (low, high) } else { (HINGE_SENSE * high, HINGE_SENSE * low) };
            // A hinge's limits a whole turn apart or more are none.
            if spec.slider || (high - low) < std::f64::consts::TAU - 1e-6 {
                joint.set_limits(axis, [low.min(high), low.max(high)]);
            }
        }
        let id = self.world.insert_impulse_joint(a.0, b.0, joint);
        if self.bullet.is_some() {
            self.bullet_joint(id, a, b, spec);
        }
        JointId(id)
    }

    /// Tells a joint's motor what to do, in the original's units and sense
    /// (`joints.md`, 1): on or off, how strong (a hinge: an impulse per
    /// sub-step, N m s; a slider: N) and how fast (a hinge: radians a
    /// second; a slider: metres a second). `wake` rouses the two bodies
    /// for it; otherwise a body at rest takes the command when something
    /// else rouses it. Nothing is done when the motor has that command
    /// already.
    pub fn drive_joint(&mut self, joint: JointId, on: bool, strength: f64, target: f64, wake: bool) {
        let Some(current) = self.world.impulse_joints.get(joint.0) else { return };
        let (axis, force, speed) = if current.data.user_data == SLIDER {
            (JointAxis::LinX, strength, target)
        } else {
            (JointAxis::AngX, strength * HINGE_SUBSTEP_RATE, HINGE_SENSE * target)
        };
        let (force, speed) = if on && force.is_finite() && speed.is_finite() { (force.max(0.0), speed) } else { (0.0, 0.0) };
        let (b1, b2) = (current.body1(), current.body2());
        // A change of the motor is a change of the joint, which the
        // library takes as a reason to look at the bodies' sleep anew:
        // changes too small to matter are not made, or a joint that holds
        // still would keep its bodies awake.
        let same = current.data.motor(axis).is_some_and(|m| {
            (m.max_force - force).abs() <= 1e-6 * force.max(1.0) && (m.target_vel - speed).abs() <= MOTOR_RESOLUTION
        });
        if !same {
            if let Some(changed) = self.world.impulse_joints.get_mut(joint.0, false) {
                changed.data.set_motor_velocity(axis, speed, MOTOR_FACTOR);
                changed.data.set_motor_max_force(axis, force);
            }
        }
        // Roused strongly even when awake: the first joint of a vehicle to
        // rouse its island wakes every body of it but resets only its own
        // two bodies' wait for sleep, and the rest would have it put back
        // to sleep at the next step.
        if wake {
            for body in [b1, b2] {
                self.world.wake_up(body, true);
            }
        }
        if self.bullet.is_some() {
            self.bullet_drive(joint.0, on, strength, target);
        }
    }

    /// Where a joint is, in the original's sense (`joints.md`, 1): a
    /// hinge's angle in radians, in (-pi, pi]; a slider's place along the
    /// X axis of its frame on the first body, in metres.
    pub fn joint_position(&self, joint: JointId) -> Option<f64> {
        if self.bullet.is_some() {
            if let Some(position) = self.bullet_joint_position(joint.0) {
                return Some(position);
            }
        }
        self.joint_place(joint)
    }

    /// The same by where the joint's two bodies are now: Bullet knows a
    /// slider's place only from its next step on.
    pub fn joint_place(&self, joint: JointId) -> Option<f64> {
        let j = self.world.impulse_joints.get(joint.0)?;
        let (b1, b2) = (self.world.bodies.get(j.body1())?, self.world.bodies.get(j.body2())?);
        let (f1, f2) = (&j.data.local_frame1, &j.data.local_frame2);
        let (r1, r2) = (*b1.rotation() * f1.rotation, *b2.rotation() * f2.rotation);
        if j.data.user_data == SLIDER {
            let o1 = b1.translation() + *b1.rotation() * f1.translation;
            let o2 = b2.translation() + *b2.rotation() * f2.translation;
            Some((o2 - o1).dot(r1 * Vector::X))
        } else {
            // As the library reads a revolute joint's angle.
            let turn = r1.inverse() * r2;
            let half = turn.x.clamp(-1.0, 1.0).asin();
            let angle = if r1.dot(r2) < 0.0 { -2.0 * half } else { 2.0 * half };
            Some(HINGE_SENSE * angle)
        }
    }

    /// How far a joint is from what it holds: how far apart the origins of
    /// its two frames are (a slider's along its axis not counted), and by
    /// how much its frames are turned against each other other than the
    /// joint lets them (a hinge's turn about its axis not counted), in
    /// metres and radians. For finding a joint built where it cannot be.
    pub fn joint_error(&self, joint: JointId) -> Option<[f64; 2]> {
        let j = self.world.impulse_joints.get(joint.0)?;
        let (b1, b2) = (self.world.bodies.get(j.body1())?, self.world.bodies.get(j.body2())?);
        let (f1, f2) = (&j.data.local_frame1, &j.data.local_frame2);
        let (r1, r2) = (*b1.rotation() * f1.rotation, *b2.rotation() * f2.rotation);
        let o1 = b1.translation() + *b1.rotation() * f1.translation;
        let o2 = b2.translation() + *b2.rotation() * f2.translation;
        let (x1, x2) = (r1 * Vector::X, r2 * Vector::X);
        let mut apart = o2 - o1;
        let turned = if j.data.user_data == SLIDER {
            apart -= x1 * apart.dot(x1);
            2.0 * (r1.inverse() * r2).w.abs().clamp(0.0, 1.0).acos()
        } else {
            x1.dot(x2).clamp(-1.0, 1.0).acos()
        };
        Some([apart.length(), turned])
    }

    /// Every hit of the segment from `from` to `to` that the group and
    /// mask let through, unsorted (`sub_1400F4BF0`).
    pub fn ray_all(&self, from: [f64; 3], to: [f64; 3], group: i32, mask: i32) -> Vec<AllHit> {
        if self.bullet.is_some() {
            return self.bullet_ray_all(from, to, group, mask);
        }
        self.library_ray_all(from, to, group, mask)
    }

    /// The nearest of [`Space::ray_all`] (`sub_1400F4A50`, `sub_1401053D0`).
    pub fn ray_first(&self, from: [f64; 3], to: [f64; 3], group: i32, mask: i32) -> Option<AllHit> {
        self.ray_all(from, to, group, mask).into_iter().min_by(|a, b| a.fraction.total_cmp(&b.fraction))
    }

    /// The same as the distance sensors and the cameras cast it (v1.15.33
    /// 0x140105980): a remote player's bodies and the ghosts are no hits.
    pub fn ray_solid(&self, from: [f64; 3], to: [f64; 3], group: i32, mask: i32) -> Vec<AllHit> {
        if self.bullet.is_some() {
            return self.bullet_ray_solid(from, to, group, mask);
        }
        self.library_ray_solid(from, to, group, mask)
    }

    /// What a sphere's box meets in the broadphase (`sub_1400F5410`).
    pub fn sphere_overlaps(&mut self, centre: [f64; 3], radius: f64, group: i32, mask: i32) -> Vec<Option<BodyId>> {
        if self.bullet.is_some() {
            return self.bullet_sphere_overlaps(centre, radius, group, mask);
        }
        self.library_sphere_overlaps(centre, radius, group, mask)
    }

    /// The hard contacts of the last step ([`HardContact`]), in the order
    /// its sub-steps found them. Only Bullet gives them: under rapier
    /// there are none (its solver's impulses are not Bullet's).
    pub fn hard_contacts(&self) -> Vec<HardContact> {
        if self.bullet.is_some() {
            return self.bullet_hard_contacts();
        }
        Vec::new()
    }

    /// As [`Space::cast_ray`], passing through all of the bodies `skip`:
    /// the pieces of one vehicle.
    pub fn cast_ray_past(&self, from: [f64; 3], direction: [f64; 3], length: f64, skip: &[BodyId]) -> Option<RayHit> {
        if self.bullet.is_some() {
            return self.bullet_ray(from, direction, length, skip);
        }
        if skip.len() <= 1 {
            return self.cast_ray(from, direction, length, skip.first().copied());
        }
        let (start, along) = (Vector::new(from[0], from[1], from[2]), Vector::new(direction[0], direction[1], direction[2]));
        let size = along.length();
        if !(size > 0.0 && size.is_finite() && length > 0.0 && start.is_finite()) {
            return None;
        }
        let ray = Ray::new(start, along / size);
        let passed = |collider: &Collider| collider.user_data == CORE || collider.parent().is_some_and(|p| skip.contains(&BodyId(p)));
        let solid = |_: ColliderHandle, collider: &Collider| !passed(collider);
        let filter = QueryFilter { predicate: Some(&solid), ..QueryFilter::default() };
        let (collider, hit) = self.world.cast_ray_and_get_normal(&ray, length, true, filter)?;
        Some(RayHit {
            distance: hit.time_of_impact,
            normal: [hit.normal.x, hit.normal.y, hit.normal.z],
            body: self.world.colliders.get(collider).and_then(|c| c.parent()).map(BodyId),
        })
    }

    /// Where a vehicle is. `None` for one that is not in the world.
    pub fn motion(&self, body: BodyId, hull_centre: [f64; 3]) -> Option<Motion> {
        let rigid = self.world.bodies.get(body.0)?;
        let turn = *rigid.rotation();
        let origin = rigid.translation() - turn * Vector::new(hull_centre[0], hull_centre[1], hull_centre[2]);
        let v = rigid.linvel();
        Some(Motion {
            position: [origin.x, origin.y, origin.z],
            rotation: [turn.x as f32, turn.y as f32, turn.z as f32, turn.w as f32],
            velocity: [v.x, v.y, v.z],
            asleep: rigid.is_sleeping(),
        })
    }

    /// One tick: the water pushes, then everything moves a sixtieth of a
    /// second on.
    pub fn step(&mut self) {
        self.step_launch();
        self.step_finish();
    }

    /// The first half of [`Space::step`]: the water's pushes and the
    /// others, given to the bodies, and the step started. Under Bullet it
    /// is made on the space's own thread (as the original's, started at
    /// the end of its scene tick, `physics_overview.md` 1.4): until it has
    /// landed, the first touch of the space waits for it
    /// ([`Space::step_finish`] waits on purpose and notes the times).
    pub fn step_launch(&mut self) {
        self.step_launch_in(&|_, _, _, frame| frame.centre[1] as f32 - 1000.0);
    }

    /// [`Space::step_launch`] in a world whose vehicles' compartments have
    /// water in them: `levels` says how high, for a body that is carried in
    /// one.
    pub fn step_launch_in(&mut self, levels: &Levels) {
        let started = std::time::Instant::now();
        let timed = crate::prof::zone(crate::prof::Zone::Water);
        // What was pushed may rouse a body at rest: before the water is
        // worked out, which is only done for bodies that move. A push
        // that is no longer made is a change as well: a vehicle that came
        // to rest on its springs wakes when the ground under them goes.
        for pushed in &self.pushed {
            if !pushed.used && (pushed.held || pushed.last == Vector::ZERO) {
                continue;
            }
            let Some(rigid) = self.world.bodies.get(pushed.handle) else { continue };
            // A push that always wakes also keeps awake: the body does
            // not come to rest under it.
            let change = (pushed.changing - pushed.last) / rigid.mass().max(f64::MIN_POSITIVE);
            if pushed.always || (rigid.is_sleeping() && change.length_squared() > WAKE_CHANGE) {
                if let Some(rigid) = self.world.bodies.get_mut(pushed.handle) {
                    rigid.wake_up(true);
                }
            }
        }
        self.steps = self.steps.wrapping_add(1);
        // The water and the air on each body that moves, worked out side
        // by side (`sub_14039C300` is a thread task per body in the
        // original too, `physics_overview.md` 4.1), each body's forces
        // then given to it in the order they were found, as one thread
        // gives them: the same sums, the same bits. The original does it for
        // the bodies at rest too, and one wakes when its water's forces are
        // no longer what they were ([`WAKE_CHANGE`], `sub_1403F0200`): here
        // those are looked at now and then.
        {
            let unit = if self.bullet.is_some() { GRAVITY } else { f64::from(crate::constants::get().gravity) };
            let cx = WaterCx { sea: self.sea.as_ref(), skin_forces: self.skin_forces, wind: self.wind, storms: self.storms.as_ref(), weather: self.weather.as_ref(), unit };
            let bodies = &self.world.bodies;
            let (holds, steps) = (&self.holds, self.steps);
            let looked = |handle: RigidBodyHandle, floating: &Floating| steps.wrapping_add(handle.into_raw_parts().0) % if floating.wetted { REST_LOOK_WET } else { REST_LOOK_DRY } == 0;
            let mut work: Vec<(RigidBodyHandle, &mut Floating, Vec<Op>)> = self
                .floating
                .iter_mut()
                .filter(|(handle, floating)| bodies.get(**handle).is_some_and(|rigid| !rigid.is_sleeping() || looked(**handle, floating)))
                .map(|(handle, floating)| (*handle, floating, Vec::new()))
                .collect();
            let plan = |_: usize, (handle, floating, ops): &mut (RigidBodyHandle, &mut Floating, Vec<Op>)| {
                if let Some(rigid) = bodies.get(*handle) {
                    water_on(rigid, floating, holds.get(handle), &cx, ops);
                }
            };
            if work.len() >= WATER_THREADS_FROM {
                crate::workers::each_mut(&mut work, plan);
            } else {
                work.iter_mut().enumerate().for_each(|(i, item)| plan(i, item));
            }
            for (handle, floating, ops) in work {
                let Some(rigid) = self.world.bodies.get_mut(handle) else { continue };
                let sum = ops.iter().fold(Vector::ZERO, |sum, op| if let Op::ForceAt(force, _) | Op::Force(force) = op { sum + *force } else { sum });
                if rigid.is_sleeping() {
                    if ((sum - floating.last) / rigid.mass().max(f64::MIN_POSITIVE)).length_squared() <= WAKE_CHANGE {
                        continue;
                    }
                    rigid.wake_up(true);
                }
                floating.last = sum;
                rigid.reset_forces(false);
                rigid.reset_torques(false);
                for op in ops {
                    match op {
                        Op::ForceAt(force, point) => rigid.add_force_at_point(force, point, false),
                        Op::Force(force) => rigid.add_force(force, false),
                        Op::Torque(torque) => rigid.add_torque(torque, false),
                        Op::GravityScale(scale) => rigid.set_gravity_scale(scale, false),
                        Op::Damping(linear, angular) => {
                            rigid.set_linear_damping(linear);
                            rigid.set_angular_damping(angular);
                        }
                    }
                }
            }
        }
        // For the next step's water, as the original's search comes after the
        // bodies' water of a tick (`sub_1404AC420`).
        self.find_carried(levels);
        let water = started.elapsed();
        drop(timed);
        let timed = crate::prof::zone(crate::prof::Zone::Pushes);
        // The pushes, on top of the water's: on bodies that move. Each
        // lasts the one step that follows, as the original's (Bullet's
        // `applyForce`, cleared after `stepSimulation`): on a body the
        // water's pass above does not clear - the ball of a class-4 wheel,
        // a ski, a door - what the last step was given is taken off first,
        // or every tick's tyre push would add to all those before it.
        for pushed in &mut self.pushed {
            if pushed.applied {
                pushed.applied = false;
                if let Some(rigid) = self.world.bodies.get_mut(pushed.handle) {
                    rigid.reset_forces(false);
                    rigid.reset_torques(false);
                }
            }
            if !pushed.used && (pushed.held || pushed.last == Vector::ZERO) {
                continue;
            }
            if self.world.bodies.get(pushed.handle).is_some_and(|rigid| !rigid.is_sleeping()) {
                if pushed.used {
                    if let Some(rigid) = self.world.bodies.get_mut(pushed.handle) {
                        rigid.add_force(pushed.force, false);
                        rigid.add_torque(pushed.torque, false);
                    }
                    pushed.applied = !self.floating.contains_key(&pushed.handle);
                }
                pushed.last = pushed.changing;
            }
            pushed.force = Vector::ZERO;
            pushed.torque = Vector::ZERO;
            pushed.changing = Vector::ZERO;
            pushed.always = false;
            pushed.used = false;
        }
        drop(timed);
        if self.bullet.is_some() {
            self.bullet_launch();
            // The sea of the tick to come, while this step is in the air
            // (`Ocean::prepare`: the same mesh, made now instead of at the
            // next tick's first question).
            if self.bullet_running() {
                if let Some(sea) = self.sea.as_ref() {
                    let _timed = crate::prof::zone(crate::prof::Zone::SeaAhead);
                    sea.prepare();
                }
            }
        } else {
            self.world.step_with_events(&OneVehicle(&self.sets), &());
        }
        self.spent = [water, started.elapsed().saturating_sub(water)];
    }

    /// The second half of [`Space::step`]: waits for a step in the air to
    /// land (nothing when none is); the wait is counted in the step's time.
    pub fn step_finish(&mut self) {
        let started = std::time::Instant::now();
        self.bullet_finish();
        self.spent[1] += started.elapsed();
    }

    /// Whether a step is in the air ([`Space::step_launch`]).
    pub fn step_in_air(&self) -> bool {
        self.bullet_running()
    }

    /// Which bodies are carried (`sub_1404AC420`, `read_water.md` 7.5): every
    /// tick, a body whose centre of mass lies in a closed compartment of
    /// another body - of the one with the fewest components of those that have
    /// more than it - stands in that compartment's water, which moves as the
    /// other body does; it is not the first tick it is not.
    fn find_carried(&mut self, levels: &Levels) {
        struct Holder<'a> {
            handle: RigidBodyHandle,
            index: usize,
            body: &'a Cargo,
            centre: [f64; 3],
            place: Vector,
            turn: Rotation,
            middle: Vector,
        }
        let bodies = &self.world.bodies;
        // A place of the grid in the world.
        let put = |place: Vector, turn: Rotation, centre: &[f64; 3], at: &[f64; 3]| place + turn * Vector::new(at[0] - centre[0], at[1] - centre[1], at[2] - centre[2]);
        let mut holders: Vec<Holder> = Vec::new();
        for (handle, hold) in &self.holds {
            let Some(rigid) = bodies.get(*handle) else { continue };
            for (index, body) in hold.bodies.iter().enumerate() {
                let Some((middle, _)) = &body.reach else { continue };
                let (place, turn) = (rigid.translation(), *rigid.rotation());
                holders.push(Holder { handle: *handle, index, body, centre: hold.centre, place, turn, middle: put(place, turn, &hold.centre, middle) });
            }
        }
        holders.sort_unstable_by_key(|h| (h.body.components, h.handle.into_raw_parts(), h.index));
        let mut found = Vec::new();
        for (handle, hold) in &self.holds {
            let Some(rigid) = bodies.get(*handle) else { continue };
            for (index, body) in hold.bodies.iter().enumerate() {
                let at = put(rigid.translation(), *rigid.rotation(), &hold.centre, &body.centre);
                let carrier = holders.iter().filter(|h| h.body.components > body.components && (h.handle, h.index) != (*handle, index)).find_map(|h| {
                    let (_, reach) = h.body.reach?;
                    if (at - h.middle).length_squared() > reach {
                        return None;
                    }
                    // The point in the holder's grid, as a cell.
                    let local = h.turn.inverse() * (at - h.place);
                    let local = [local.x, local.y, local.z];
                    let cell = [0, 1, 2].map(|i| ((local[i] + h.centre[i]) / f64::from(VOXEL) + 0.5).floor() as i32);
                    Some((h, crate::state::compartment_at(&h.body.compartments, cell)?))
                });
                let within = carrier.and_then(|(h, room)| {
                    let origin = put(h.place, h.turn, &h.centre, &[0.0; 3]);
                    let frame = crate::drive::BodyFrame::new([origin.x, origin.y, origin.z], [h.turn.x, h.turn.y, h.turn.z, h.turn.w].map(|v| v as f32), [0.0; 3], [0.0; 3], 0.0);
                    let height = levels(BodyId(h.handle), h.index, room, &frame);
                    // Its motion at the place, but with the arm the other way
                    // round (0x1404AC420: from the body to the holder).
                    let holder = bodies.get(h.handle)?;
                    let (v, w) = (holder.linvel(), holder.angvel());
                    let com = put(h.place, h.turn, &h.centre, &h.body.centre);
                    let v = v + w.cross(com - h.place);
                    let turning = w.cross(com - at);
                    Some(Level { height, velocity: [(turning.x + v.x) as f32, (turning.y + v.y) as f32, (turning.z + v.z) as f32] })
                });
                if within.is_some() || body.within.is_some() {
                    found.push((*handle, index, within));
                }
            }
        }
        for (handle, index, within) in found {
            if let Some(body) = self.holds.get_mut(&handle).and_then(|hold| hold.bodies.get_mut(index)) {
                body.within = within;
            }
        }
    }

    /// How long the last [`Space::step`] took: working out the water, then
    /// the rest (the pushes and the library's step).
    pub fn spent(&self) -> [std::time::Duration; 2] {
        self.spent
    }

    /// How many vehicles are in the world and how many of them move.
    pub fn counts(&self) -> (usize, usize) {
        let awake = self.floating.keys().filter(|h| self.world.bodies.get(**h).is_some_and(|b| !b.is_sleeping())).count();
        (self.floating.len(), awake)
    }

    /// Where vehicles' shapes are in each other after the last step, the
    /// deepest first: for finding what pushes the bodies of a vehicle
    /// apart. Only pairs of two bodies; the ground is left out.
    pub fn overlaps(&self) -> Vec<Overlap> {
        if self.bullet.is_some() {
            return self.bullet_overlaps();
        }
        let mut found = Vec::new();
        for pair in self.world.narrow_phase.contact_pairs() {
            let (Some(c1), Some(c2)) = (self.world.colliders.get(pair.collider1), self.world.colliders.get(pair.collider2)) else { continue };
            let (Some(b1), Some(b2)) = (c1.parent(), c2.parent()) else { continue };
            let part = |collider: &Collider, index: u32| {
                let shape = collider.shape().as_compound().and_then(|c| c.shapes().get(index as usize));
                shape.map_or((false, [f64::NAN; 3]), |(pose, shape)| {
                    let t = pose.translation;
                    (shape.as_convex_polyhedron().is_some() || shape.as_round_convex_polyhedron().is_some(), [t.x, t.y, t.z])
                })
            };
            for manifold in pair.manifolds() {
                let Some(deepest) = manifold.points.iter().map(|p| p.dist).min_by(f64::total_cmp) else { continue };
                if deepest >= 0.0 {
                    continue;
                }
                let (s1, a1) = part(c1, manifold.subshape1);
                let (s2, a2) = part(c2, manifold.subshape2);
                found.push(Overlap { bodies: [BodyId(b1), BodyId(b2)], depth: -deepest, sloped: [s1, s2], parts: [a1, a2] });
            }
        }
        found.sort_by(|a, b| b.depth.total_cmp(&a.depth));
        found
    }
}

/// Two bodies' shapes in each other ([`Space::overlaps`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Overlap {
    pub bodies: [BodyId; 2],
    /// Metres.
    pub depth: f64,
    /// Whether each side's part is a slope ([`crate::shape`]) and not a
    /// box.
    pub sloped: [bool; 2],
    /// The middle of each side's part, from its body's centre of mass in
    /// the body's own directions.
    pub parts: [[f64; 3]; 2],
}

/// What holds two bodies that connectors have locked together
/// (`crate::logic::connector::Bond`, `reference/notes/joints.md` 4.4).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BondSpec {
    /// The two bodies held as they are now, the two points `origins` (from
    /// each body's centre of mass, in its own directions) brought together;
    /// the bodies pass through each other (`btFixedConstraint`).
    /// With `align`, the second body is held turned as it would be after
    /// the turn that brings the direction `align[0]` onto `align[2]` and
    /// then `align[1]` about it onto `align[3]` (all in the world): the
    /// quarter-turn snap of the fixed connectors.
    Fixed { origins: [[f64; 3]; 2], align: Option<[[f64; 3]; 4]> },
    /// The two points brought together and the two bodies held turned as
    /// their grids were built - both frames unturned - passing through
    /// each other: the weld of a custom door's panel
    /// (`sub_1400F6A80` from `sub_1403AD3B0`, `btFixedConstraint`).
    Weld { origins: [[f64; 3]; 2] },
    /// The two points held together and the two frames held as one, the
    /// bodies passing through each other: `rows` are each frame's axes in
    /// its body's directions (the game's matrices, rows the axes), the
    /// fixed constraint of two dock doors (`sub_1402EE020`).
    Frames { origins: [[f64; 3]; 2], rows: [[[f64; 3]; 3]; 2] },
    /// The two points held together, the bodies free to turn about them
    /// and colliding (`btPoint2PointConstraint`).
    Ball { origins: [[f64; 3]; 2] },
    /// The two points held together, turning about `axis` (in the first
    /// body's directions) only.
    Hinge { origins: [[f64; 3]; 2], axis: [f64; 3] },
}

/// The turn that brings `from` onto `to` and then, about `to`, `from_up`
/// (as the first turn left it) onto `to_up`.
fn align_turn(from: Vector, from_up: Vector, to: Vector, to_up: Vector) -> Rotation {
    let (from, to) = (from.normalize_or_zero(), to.normalize_or_zero());
    if from == Vector::ZERO || to == Vector::ZERO {
        return Rotation::IDENTITY;
    }
    let first = Rotation::from_rotation_arc(from, to);
    let up = first * from_up;
    let flat = |u: Vector| (u - to * u.dot(to)).normalize_or_zero();
    let (p, q) = (flat(up), flat(to_up));
    if p == Vector::ZERO || q == Vector::ZERO {
        return first;
    }
    let angle = p.cross(q).dot(to).atan2(p.dot(q));
    Rotation::from_axis_angle(to, angle) * first
}

/// What tells a connector's joint apart (`user_data`).
const BOND: u128 = 3;

impl Space {
    /// Joins two bodies as connectors do (see [`BondSpec`]), and rouses
    /// them.
    pub fn add_bond(&mut self, a: BodyId, b: BodyId, spec: &BondSpec) -> Option<JointId> {
        let (ra, rb) = (*self.world.bodies.get(a.0)?.rotation(), *self.world.bodies.get(b.0)?.rotation());
        let v = |p: [f64; 3]| Vector::new(p[0], p[1], p[2]);
        // The second body's frame turned so that the bodies' turn against
        // each other now is what is held.
        let rb = match *spec {
            BondSpec::Fixed { align: Some([from, from_up, to, to_up]), .. } => align_turn(v(from), v(from_up), v(to), v(to_up)) * rb,
            _ => rb,
        };
        let relative = rb.inverse() * ra;
        let joint = match *spec {
            BondSpec::Fixed { origins, .. } => GenericJointBuilder::new(JointAxesMask::LOCKED_FIXED_AXES)
                .local_frame1(Pose::from_parts(v(origins[0]), Rotation::IDENTITY))
                .local_frame2(Pose::from_parts(v(origins[1]), relative))
                .contacts_enabled(false),
            BondSpec::Frames { origins, rows } => {
                let turn = |r: [[f64; 3]; 3]| Rotation::from_mat3(&Matrix::from_cols(v(r[0]), v(r[1]), v(r[2]))).normalize();
                GenericJointBuilder::new(JointAxesMask::LOCKED_FIXED_AXES)
                    .local_frame1(Pose::from_parts(v(origins[0]), turn(rows[0])))
                    .local_frame2(Pose::from_parts(v(origins[1]), turn(rows[1])))
                    .contacts_enabled(false)
            }
            BondSpec::Weld { origins } => GenericJointBuilder::new(JointAxesMask::LOCKED_FIXED_AXES)
                .local_frame1(Pose::from_parts(v(origins[0]), Rotation::IDENTITY))
                .local_frame2(Pose::from_parts(v(origins[1]), Rotation::IDENTITY))
                .contacts_enabled(false),
            BondSpec::Ball { origins } => GenericJointBuilder::new(JointAxesMask::LOCKED_SPHERICAL_AXES)
                .local_frame1(Pose::from_parts(v(origins[0]), Rotation::IDENTITY))
                .local_frame2(Pose::from_parts(v(origins[1]), relative))
                .contacts_enabled(true),
            BondSpec::Hinge { origins, axis } => {
                // The library's hinge turns about its frames' X axis.
                let turn = Rotation::from_rotation_arc(Vector::X, v(axis).normalize());
                GenericJointBuilder::new(JointAxesMask::LOCKED_REVOLUTE_AXES)
                    .local_frame1(Pose::from_parts(v(origins[0]), turn))
                    .local_frame2(Pose::from_parts(v(origins[1]), relative * turn))
                    .contacts_enabled(true)
            }
        };
        let mut joint = joint.user_data(BOND).build();
        if SOFT_JOINTS {
            let _ = joint.set_softness(joint_softness());
        }
        let id = self.world.insert_impulse_joint(a.0, b.0, joint);
        if self.bullet.is_some() {
            self.bullet_bond(id, a, b, spec);
        }
        self.wake(a);
        self.wake(b);
        Some(JointId(id))
    }

    /// A joint's feedback on or off (`sub_1400F9490`,
    /// `event_set_constraint_ball_socket_feedback`).
    pub fn set_joint_feedback(&mut self, joint: JointId, on: bool) {
        if self.bullet.is_some() {
            self.bullet_feedback(joint.0, on);
        }
    }

    /// What a joint last applied: under Bullet the constraint's
    /// `m_appliedImpulse` after the last sub-step (its last solver row,
    /// N s), which the original copies into a ball socket's `+80` after
    /// every step (`sub_1400F44D0`); under rapier the joint's impulse along
    /// its last locked axis, z, standing in for it.
    pub fn joint_applied_impulse(&self, joint: JointId) -> Option<f64> {
        if self.bullet.is_some() {
            return self.bullet_applied_impulse(joint.0);
        }
        self.world.impulse_joints.get(joint.0).map(|j| j.impulses[2])
    }

    /// Whether a body stays where it is (mass 0 to the original).
    pub fn is_static(&self, body: BodyId) -> bool {
        self.world.bodies.get(body.0).is_some_and(|b| !b.is_dynamic())
    }

    /// A static body at `at` that nothing collides with: what a joint
    /// to the ground holds on to (the ground of the original is static
    /// bodies, the Mag-All's ball socket takes one of them as its second
    /// body, `sub_1402F0C90` 0x1402F1180). Taken out as any body
    /// ([`Space::remove`]).
    pub fn add_anchor(&mut self, at: [f64; 3]) -> BodyId {
        let body = RigidBodyBuilder::fixed().translation(Vector::new(at[0], at[1], at[2]));
        let shape = ColliderBuilder::ball(0.01).sensor(true).collision_groups(InteractionGroups::none()).density(0.0);
        let (handle, _) = self.world.insert(body, shape);
        if self.bullet.is_some() {
            self.bullet_point_anchor(handle);
        }
        BodyId(handle)
    }

    /// Takes a joint out of the world, rousing the bodies it held.
    pub fn remove_joint(&mut self, joint: JointId) {
        if self.bullet.is_some() {
            self.bullet_remove_joint(joint.0);
        }
        if let Some(j) = self.world.impulse_joints.get(joint.0) {
            let (b1, b2) = (j.body1(), j.body2());
            self.world.remove_impulse_joint(joint.0);
            self.wake(BodyId(b1));
            self.wake(BodyId(b2));
        }
    }

    /// Puts a body where [`Space::frame`] said it was, moving as it said:
    /// the place of its origin, how it is turned, the speed of its centre
    /// of mass and its spin. What the original's vehicle state reads back
    /// into a body's rigid body when a vehicle is loaded again
    /// (`sub_1403D60C0` with flags 2, `physics`). The body is roused.
    pub fn set_frame(&mut self, body: BodyId, centre: [f64; 3], rotation: [f32; 4], velocity: [f64; 3], spin: [f64; 3]) {
        let Some(rigid) = self.world.bodies.get_mut(body.0) else { return };
        let [x, y, z, w] = rotation.map(f64::from);
        let turn = Rotation::from_xyzw(x, y, z, w);
        rigid.set_position(Pose::from_parts(Vector::new(centre[0], centre[1], centre[2]), turn), true);
        let (v, s) = (Vector::new(velocity[0], velocity[1], velocity[2]), Vector::new(spin[0], spin[1], spin[2]));
        rigid.set_linvel(v, true);
        rigid.set_angvel(s, true);
        // Bullet's speed is of the body's origin, the library's of its
        // centre of mass ([`Space::bullet_finish`] adds the difference).
        let offset = turn * rigid.local_center_of_mass();
        let at_origin = v - s.cross(offset);
        if self.bullet.is_some() {
            self.bullet_set_frame(body.0, centre, [x, y, z, w], [at_origin.x, at_origin.y, at_origin.z], spin);
        }
        self.body_seen(body.0);
    }

    /// Whose the body is, any number: what there is not enough of in a step
    /// for a crowd of bodies is shared out by owner (sw-bullet's `set_owner`).
    pub fn set_owner(&mut self, body: BodyId, owner: u64) {
        self.bullet_owner(body, (owner.wrapping_mul(0x9E37_79B9_7F4A_7C15) >> 33).max(1) as u32);
    }

    /// The mark of its owner, the same for all that are his; 0 for none, and
    /// without Bullet.
    pub fn owner_mark(&self, body: BodyId) -> u32 {
        self.bullet_owned_by(body)
    }

    /// Rouses a body at rest.
    pub fn wake(&mut self, body: BodyId) {
        if self.world.bodies.get(body.0).is_some_and(|b| b.is_dynamic()) {
            self.world.wake_up(body.0, true);
        }
    }
}

/// What [`Space::step`]'s water pass reads besides a body: the sea, the
/// faces' forces on or off, the wind, the storms.
struct WaterCx<'a> {
    sea: Option<&'a Ocean>,
    skin_forces: bool,
    wind: [f32; 2],
    storms: Option<&'a crate::weather::Weather>,
    /// The game's weather, each body's wind sampled of it where the body is
    /// ([`Space::set_weather`]); without, `wind` and `storms`.
    weather: Option<&'a crate::weather::Weather>,
    /// What a body's gravity scale is a share of: [`GRAVITY`] for Bullet's
    /// ([`Space::bullet_send`]), the library's own world's.
    unit: f64,
}

/// Bodies at least this many in the water pass and it is worked out on
/// the workers (`crate::workers`); fewer, on the tick's thread.
const WATER_THREADS_FROM: usize = 2;

/// What the water pass does to a rigid body, in the order it does it.
enum Op {
    ForceAt(Vector, Vector),
    Force(Vector),
    Torque(Vector),
    GravityScale(f64),
    Damping(f64, f64),
}

/// The water and the air on one rigid body that moves (`sub_1403CBAE0` ->
/// `sub_14039C300` per original body, `sub_14039BEC0`): what it does to the
/// body, in order, into `ops` (its forces are cleared before them); its
/// water objects' fields kept from tick to tick updated.
fn water_on(rigid: &RigidBody, floating: &mut Floating, hold: Option<&Hold>, cx: &WaterCx<'_>, ops: &mut Vec<Op>) {
    let cell = f64::from(VOXEL);
        let (at, turn) = (rigid.translation(), *rigid.rotation());
        let axes = [turn * Vector::X, turn * Vector::Y, turn * Vector::Z];
        let rows = [0, 1, 2].map(|i| [axes[0][i], axes[1][i], axes[2][i]]);
        let place = [at.x, at.y, at.z];
        let centre = floating.centre;
        // A place in the grid, in the world.
        let world = |p: [f64; 3]| {
            let d = [0, 1, 2].map(|i| p[i] - centre[i]);
            [0, 1, 2].map(|i| place[i] + rows[i][0] * d[0] + rows[i][1] * d[1] + rows[i][2] * d[2])
        };
        let (v, w) = (rigid.linvel(), rigid.angvel());
        // The height of the bodies' frames (`Wm[13]`, `read_aero.md`
        // 1.1): the grid's origin, which they share here.
        let frame_y = world([0.0; 3])[1];
        // The water of each original body the rigid body is made of,
        // summed (`sub_1403CBAE0` -> `sub_14039C300` per body), and
        // each body's damping (`sub_14039BEC0`), weighed by its mass
        // into the one rigid body's.
        let (mut under_all, mut amount_all) = (0.0, 0.0);
        let (mut linear_sum, mut angular_sum, mut mass_sum) = (0.0, 0.0, 0.0);
        floating.wetted = false;
        for (index, wet) in floating.bodies.iter_mut().enumerate() {
            // The water of the compartment it is carried in.
            let within = hold.and_then(|hold| hold.bodies.get(index)?.within);
            let amount = wet.cells.amount();
            amount_all += amount;
            // Its own centre of mass, and how it moves (`B+2696`).
            let com = world(wet.centre);
            let r = [com[0] - at.x, com[1] - at.y, com[2] - at.z];
            let velocity = [v.x + w.y * r[2] - w.z * r[1], v.y + w.z * r[0] - w.x * r[2], v.z + w.x * r[1] - w.y * r[0]];
            let speed = (velocity[0] * velocity[0] + velocity[1] * velocity[1] + velocity[2] * velocity[2]).sqrt();
            if !wet.active {
                // Inactive (`B+2384` 0): no buoyancy and no forces on the
                // faces, and `D` 0.4, which it keeps (`sub_14039C300`
                // 0x14039ca0b).
                wet.d = air::DRAG_WITHOUT_HULL;
            } else {
                // Its box in the world (`body+1368`): its solid
                // voxels', or its cells'.
                let bounds = match wet.bounds {
                    Some((lo, hi)) => {
                        let middle = world([0, 1, 2].map(|i| (lo[i] + hi[i]) / 2.0));
                        let half = [0, 1, 2].map(|i| (hi[i] - lo[i]) / 2.0);
                        let reach = [0, 1, 2].map(|i| rows[i][0].abs() * half[0] + rows[i][1].abs() * half[1] + rows[i][2].abs() * half[2]);
                        Some(([0, 1, 2].map(|i| middle[i] - reach[i]), [0, 1, 2].map(|i| middle[i] + reach[i])))
                    }
                    None => wet.cells.world_box(centre, place, rows),
                };
                // The patch of the sea around it, at most 6 x 6 heights
                // (`sub_140209C70`, `read_water.md` 4.1); a body above
                // the highest any water can stand asks nothing of the
                // sea.
                let patch = match (&cx.sea, bounds) {
                    _ if within.is_some() => None,
                    (Some(sea), Some((low, high))) if low[1] <= sea.highest() => Some(sea.patch(low, high)),
                    _ => None,
                };
                let level = within.unwrap_or(Level { height: 0.0, velocity: [0.0; 3] });
                floating.wetted |= patch.is_some() || within.is_some();
                // The largest side of its box: how deep the walks go
                // (2.2). The box is `body+1368`, the union of the
                // body's render chunks' boxes (`sub_1403828C0` on
                // `body+1344`, from `sub_1403B7830`), in the body's own
                // axes: it does not grow as the body turns. Taken as
                // the box of its solid voxels [I: the chunks' meshes
                // were not read].
                let side = |(low, high): ([f64; 3], [f64; 3])| (0..3).map(|i| high[i] - low[i]).fold(0.0, f64::max);
                let largest = wet.bounds.or(bounds).map_or(0.0, side);
                let limit = crate::buoyancy::depth_limit(largest);
                let found = match &patch {
                    Some(patch) => wet.cells.under_limited(centre, place, rows, patch, limit),
                    None => wet.cells.under_limited(centre, place, rows, &level, limit),
                };
                let under = found.cells;
                under_all += under;
                if under > 0.0 {
                    // `B+2380 * 1000 * V / k` at the cells' middle (2.3).
                    let lift = wet.gravity * GRAVITY * wet.density * under * cell * cell * cell;
                    let moment = Vector::new(found.moment[0], found.moment[1], found.moment[2]);
                    ops.push(Op::ForceAt(Vector::new(0.0, lift, 0.0), moment / under));
                }
                if cx.skin_forces {
                    // The faces of its skin, about its own centre of
                    // mass, with its own mass (2.4-2.6).
                    let moving = skin::Moving {
                        centre: com,
                        com: wet.centre,
                        turn: rows,
                        velocity,
                        spin: [w.x, w.y, w.z],
                        mass: wet.mass,
                        // The weather's wind at the body (`body+5248`),
                        // thinned with height, less the shelter; none
                        // while carried.
                        wind: if within.is_some() {
                            [0.0; 3]
                        } else if let Some(weather) = &cx.weather {
                            body_wind(weather, world([0.0; 3]))
                        } else {
                            let thick = air::air(frame_y) as f32 * (1.0 - SHELTER);
                            let mut wind = [cx.wind[0] * thick, 0.0, cx.wind[1] * thick];
                            if let Some(storms) = &cx.storms {
                                let at = world([0.0; 3]);
                                let (with, without) = (storms.sample_with(at, true).wind, storms.sample_with(at, false).wind);
                                for i in 0..3 {
                                    wind[i] += (with[i] - without[i]) * (1.0 - SHELTER);
                                }
                            }
                            wind
                        },
                    };
                    let felt = match &patch {
                        Some(patch) => wet.skin.forces(&moving, patch, skin::depths(largest)),
                        None => wet.skin.forces(&moving, &level, skin::depths(largest)),
                    };
                    wet.felt = [felt.force, felt.torque];
                    if felt.force.iter().chain(&felt.torque).all(|f| f.is_finite()) {
                        ops.push(Op::ForceAt(Vector::new(felt.force[0], felt.force[1], felt.force[2]), Vector::new(com[0], com[1], com[2])));
                        ops.push(Op::Torque(Vector::new(felt.torque[0], felt.torque[1], felt.torque[2])));
                    }
                }
                // The worker's damping inputs (`read_aero.md` 1.2): `D`
                // by the share under water only for a compact body,
                // else kept; the spin's above 50 m/s; the buoyancy
                // damping.
                let (displaced, total) = (under * cell * cell * cell, amount * cell * cell * cell);
                let submerged = if total > MIN_VOLUME { displaced / total } else { 0.0 };
                if wet.compact {
                    wet.d = if total > MIN_VOLUME { (DAMPING_IN_WATER + DAMPING_SUBMERGED * submerged) as f32 } else { DAMPING_IN_WATER as f32 };
                }
                let game = crate::constants::get();
                wet.spin = (((speed - f64::from(game.air_high_speed_threshold)) / 100.0).max(0.0) as f32).clamp(0.0, 0.9);
                // `B+2768`, of which the spin's damping takes a tenth
                // (`read_aero.md` 1.3).
                wet.buoyant = game.buoyancy_damping + game.buoyancy_damping_submerged * submerged as f32;
            }
            // `sub_14039BEC0`: the same rule in the water and in the air.
            let slowed = air::damping(frame_y, speed as f32, wet.d, wet.buoyant, wet.spin);
            linear_sum += f64::from(slowed.linear) * wet.mass;
            angular_sum += f64::from(slowed.angular) * wet.mass;
            mass_sum += wet.mass;
        }
        let share = if amount_all > 0.0 { under_all / amount_all } else { 0.0 };
        // What the tanks hold weighs on the body where they are, less
        // with height as all such weights (`fluids.md`, 5.1).
        for (from, newtons) in &floating.carried {
            let point = at + turn * Vector::new(from[0], from[1], from[2]);
            let fading = (1.0 - point.y / HIGH).clamp(0.0, 1.0);
            ops.push(Op::ForceAt(Vector::new(0.0, -newtons * fading, 0.0), point));
        }
        // Without the forces on the faces, a stand-in: the water takes
        // speed sideways and spin in proportion to how much of the hull
        // is under it ([`WATER_DRAG`]).
        let drag_share = if cx.skin_forces {
            0.0
        } else {
            if under_all > 0.0 {
                let slowed = -rigid.mass() * WATER_DRAG * share;
                ops.push(Op::Force(Vector::new(v.x * slowed, 0.0, v.z * slowed)));
            }
            share
        };
        if floating.flying {
            // The gravity of its height (`flight.md`, 1.2, 2.1):
            // `(f32)(G(y, v) / 10) * obj.gravity`, `y` the height of the
            // body's centre (`obj+128`, the read-back origin of the
            // Bullet body).
            let velocity = [v.x as f32, v.y as f32, v.z as f32];
            let g = air::body_gravity(rigid.center_of_mass().y, velocity, (GRAVITY * floating.gravity) as f32);
            ops.push(Op::GravityScale(if cx.unit != 0.0 { f64::from(g) / cx.unit } else { 0.0 }));
        }
        // The damping of every vehicle body that is not static, in the
        // water and in the air (`read_aero.md` 1.1, 1.3): the bodies of
        // a rigid body that holds several by their masses [I].
        let (linear, angular) = if mass_sum > 0.0 { (linear_sum / mass_sum, angular_sum / mass_sum) } else { (0.1, 0.1) };
        ops.push(Op::Damping(per_second(linear), per_second(angular) + WATER_DRAG * drag_share));
}

/// The damping to ask of the library for a body that is to lose the share
/// `lost` of its speed in a second: the library slows a body by
/// `1 / (1 + dt * damping)` a step, the original by `(1 - lost) ^ dt`.
fn per_second(lost: f64) -> f64 {
    ((1.0 - lost.clamp(0.0, 0.99)).powf(-STEP) - 1.0) / STEP
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mass::{BodyMass, Solid};

    /// A hull of a box of voxels, hollow when `shell`.
    fn hull(mass: f32, lo: [i32; 3], hi: [i32; 3], shell: bool) -> Hull {
        let mut solid = Vec::new();
        for x in lo[0]..=hi[0] {
            for y in lo[1]..=hi[1] {
                for z in lo[2]..=hi[2] {
                    let wall = (0..3).any(|i| [x, y, z][i] == lo[i] || [x, y, z][i] == hi[i]);
                    if !shell || wall {
                        solid.push(Solid { position: [x, y, z], shape: 0 });
                    }
                }
            }
        }
        let centre = [0, 1, 2].map(|i| (lo[i] + hi[i]) as f32 * 0.125);
        Hull::of(&[BodyMass { mass, centre, solid, wheels: Vec::new(), reserved: Vec::new(), displaced: None, skin: None, carried: Vec::new(), boxes: Vec::new(), turns: Vec::new() }]).unwrap()
    }

    #[test]
    fn what_sinks_comes_to_lie_on_the_sea_floor() {
        // The open sea under tile (8, 30): the floor is about 304 m down.
        let floor = crate::ground::sea_floor::triangles(&[], 8, 30);
        let mut space = Space::new();
        assert_eq!(space.add_ground(&floor), 32);
        // A box too heavy to float, let go a few metres above the floor.
        let stone = hull(900.0, [0, 0, 0], [7, 3, 7], true);
        let body = space.add_vehicle(&stone, [8060.0, -296.0, 30040.0], [0.0, 0.0, 0.0, 1.0], false);
        let end = run(&mut space, body, &stone, 3000);
        assert!(end.position[1] > -312.0 && end.position[1] < -297.0, "{end:?}");
        assert!(end.velocity.iter().all(|v| v.abs() < 0.05), "{end:?}");
    }

    /// Over the waves, on the map's scale of them too, no water comes
    /// within a metre under a place that is said to be dry.
    #[test]
    fn a_dry_place_has_no_water_near_it() {
        let mut space = Space::new();
        assert!(space.dry([0.0, 1.1, 0.0]) && !space.dry([0.0, 0.9, 0.0]));
        let mut sea = Ocean::new(29_718);
        sea.set_params([0.0, 0.4, 5.0e-5]);
        sea.set_scale(Some(std::sync::Arc::new(crate::waves::WaveScale::of_host([(0, 0), (20, -3)]))));
        for tick in 1..300 {
            sea.advance(tick);
        }
        space.set_sea(Some(sea));
        let mut highest = 0.0f64;
        for k in 0..20_000 {
            let far = if k % 2 == 0 { 119_000.0 } else { 900.0 };
            let (x, z) = ((f64::from(k) * 0.713).sin() * far, (f64::from(k) * 1.319).cos() * far);
            let water = space.water_height(x, z);
            highest = highest.max(water);
            assert!(!space.dry([x, water + 0.99, z]), "{x} {z}: {water}");
        }
        assert!(highest > 0.5 && space.dry([5.0, space.sea().unwrap().highest() + 1.01, 5.0]), "{highest}");
        assert!(!space.dry([DRY_WITHIN, 1e4, 0.0]) && !space.dry([0.0, f64::NAN, 0.0]));
    }

    /// `sub_140458460`: what carries a body is counted in components
    /// (`+1024`), not in cells: a big plain box with few of them does not
    /// carry a small thing with many.
    #[test]
    fn a_body_is_carried_by_one_with_more_components() {
        let room: Vec<([i32; 3], u32)> = (1..7).flat_map(|x| (1..7).flat_map(move |y| (1..7).map(move |z| ([x, y, z], 0)))).collect();
        let of = |components: usize, lo: i32, hi: i32, compartments: Vec<([i32; 3], u32)>| {
            let solid: Vec<Solid> = (lo..=hi).flat_map(|x| (lo..=hi).flat_map(move |y| (lo..=hi).map(move |z| [x, y, z]))).filter(|c| c.iter().any(|v| *v == lo || *v == hi)).map(|position| Solid { position, shape: 0 }).collect();
            let skin = crate::state::Water { compartments, components, ..Default::default() };
            Hull::of(&[BodyMass { mass: 500.0, centre: [(lo + hi) as f32 * 0.125; 3], solid, wheels: Vec::new(), reserved: Vec::new(), displaced: None, skin: Some(skin), carried: Vec::new(), boxes: Vec::new(), turns: Vec::new() }]).unwrap()
        };
        for (box_has, thing_has, want) in [(20, 5, true), (5, 20, false), (5, 5, false)] {
            let mut space = Space::new();
            let still = [0.0, 0.0, 0.0, 1.0];
            let holder = space.add_vehicle(&of(box_has, 0, 7, room.clone()), [0.0, 500.0, 0.0], still, false);
            let thing = space.add_vehicle(&of(thing_has, 3, 4, Vec::new()), [0.0, 500.0, 0.0], still, false);
            space.step();
            assert_eq!((space.carried(holder), space.carried(thing)), (false, want), "{box_has} {thing_has}");
        }
    }

    #[test]
    fn a_vehicle_stands_on_its_wheels() {
        use crate::mass::WheelShape;
        // A plate of 2 x 0.25 x 3 m with a wheel of 0.5 m at each corner,
        // the axles across it at the plate's height.
        let solid = (0..8).flat_map(|x| (0..12).map(move |z| Solid { position: [x, 0, z], shape: 0 })).collect();
        let wheels = [(-0.25, 0.25), (2.0, 0.25), (-0.25, 2.5), (2.0, 2.5)]
            .map(|(x, z)| WheelShape { centre: [x, 0.0, z], axle: [1.0, 0.0, 0.0], radius: 0.5, width: 0.25 })
            .to_vec();
        let cart = Hull::of(&[BodyMass { mass: 400.0, centre: [0.875, 0.0, 1.375], solid, wheels, reserved: Vec::new(), displaced: None, skin: None, carried: Vec::new(), boxes: Vec::new(), turns: Vec::new() }]).unwrap();
        assert_eq!(cart.wheels.len(), 4);
        let floor = [[-10.0, 3.0, -10.0], [-10.0, 3.0, 10.0], [10.0, 3.0, 10.0], [-10.0, 3.0, -10.0], [10.0, 3.0, 10.0], [10.0, 3.0, -10.0]];
        let mut space = Space::new();
        space.add_ground(&floor);
        let body = space.add_vehicle(&cart, [0.0, 4.0, 0.0], [0.0, 0.0, 0.0, 1.0], false);
        let end = run(&mut space, body, &cart, 600);
        // The axles half a metre above the floor, not the plate on it (less
        // the contact slop the discs sink by).
        assert!((end.position[1] - (3.5 - CONTACT_SLOP)).abs() < 0.03, "{end:?}");
        assert!(end.rotation[3].abs() > 0.999 && end.asleep, "{end:?}");
    }

    fn run(space: &mut Space, body: BodyId, hull: &Hull, ticks: usize) -> Motion {
        for _ in 0..ticks {
            space.step();
        }
        space.motion(body, hull.centre).unwrap()
    }

    #[test]
    fn a_thing_falls_as_in_the_original() {
        // The recorded tractor, let go at rest: 0.0380 m in the first five
        // ticks, then 0.0706 and 0.0699 m more in each five after - free
        // fall under 10 m/s2 is 0.0694.
        let crate_ = hull(100.0, [0, 0, 0], [3, 3, 3], false);
        let mut space = Space::new();
        let body = space.add_vehicle(&crate_, [0.0, 500.0, 0.0], [0.0, 0.0, 0.0, 1.0], false);
        let mut heights = vec![500.0];
        for _ in 0..4 {
            heights.push(run(&mut space, body, &crate_, 5).position[1]);
        }
        let fallen: Vec<f64> = heights.windows(2).map(|w| w[0] - w[1]).collect();
        assert!((fallen[0] - 0.0380).abs() < 0.003, "{fallen:?}");
        for pair in fallen.windows(2) {
            assert!((pair[1] - pair[0] - 0.0694).abs() < 0.003, "{fallen:?}");
        }
        assert_eq!(space.counts(), (1, 1));
    }

    #[test]
    fn a_thing_lands_on_the_ground_and_comes_to_rest() {
        // A floor 20 m square at height 3, two triangles; a crate of one
        // metre let go a metre and a half above it, a little turned.
        let floor = [[-10.0, 3.0, -10.0], [-10.0, 3.0, 10.0], [10.0, 3.0, 10.0], [-10.0, 3.0, -10.0], [10.0, 3.0, 10.0], [10.0, 3.0, -10.0]];
        let crate_ = hull(100.0, [0, 0, 0], [3, 3, 3], false);
        let mut space = Space::new();
        assert_eq!(space.add_ground(&floor), 2);
        let body = space.add_vehicle(&crate_, [0.0, 4.5, 0.0], [0.0, 0.1, 0.0, 0.995], false);
        let end = run(&mut space, body, &crate_, 600);
        // The lowest voxel reaches from an eighth below the grid's origin,
        // and rests as deep in the floor as the contact slop lets it.
        assert!((end.position[1] - (3.125 - CONTACT_SLOP)).abs() < 0.02, "{end:?}");
        assert!(end.position[0].abs() < 0.3 && end.position[2].abs() < 0.3, "{end:?}");
        assert!(end.velocity.iter().all(|v| v.abs() < 0.01), "{end:?}");
        assert!(end.asleep, "at rest, it is left alone: {end:?}");
        assert_eq!(space.counts(), (1, 0));
        // A vehicle that is fixed stays whatever is under it.
        let fixed = space.add_vehicle(&crate_, [5.0, 40.0, 5.0], [0.0, 0.0, 0.0, 1.0], true);
        assert_eq!(run(&mut space, fixed, &crate_, 60).position, [5.0, 40.0, 5.0]);
        space.remove(body);
        assert_eq!(space.motion(body, crate_.centre), None);
    }

    #[test]
    fn a_thing_floats_as_deep_as_its_weight_asks() {
        // A closed box of 2 x 1 x 2 m weighing 100 kg: 4 m3 that displace a
        // tenth of real water, so a quarter of a metre of it under water
        // carries it - its bottom, an eighth below the grid's origin, at
        // -0.25.
        let pontoon = hull(100.0, [0, 0, 0], [7, 3, 7], true);
        assert!((pontoon.volume() - 4.0).abs() < 1e-9);
        // Put in an eighth of a metre above where it floats, and given
        // fifty seconds: dropped from higher, a hull this light goes on
        // bouncing out of the water for long, and in the water it rocks up
        // and down for some ten seconds an e-fold, since nothing but the
        // original's damping (`0.2 + 0.4 V / total`) slows it that way -
        // the drag on its faces, which would, is not worked out
        // (`WATER_DRAG`).
        let mut space = Space::new();
        let body = space.add_vehicle(&pontoon, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0], false);
        let end = run(&mut space, body, &pontoon, 3000);
        assert!((end.position[1] - (-0.25 + 0.125)).abs() < 0.03, "{end:?}");
        assert!(end.velocity.iter().all(|v| v.abs() < 0.02), "{end:?}");
        // Upright: it has not rolled over.
        assert!(end.rotation[3].abs() > 0.999, "{end:?}");
        // The same box weighing more than the water it can displace sinks
        // to the floor of the sea.
        let stone = hull(900.0, [0, 0, 0], [7, 3, 7], true);
        let body = space.add_vehicle(&stone, [30.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0], false);
        let end = run(&mut space, body, &stone, 3000);
        assert!(end.position[1] < -20.0, "{end:?}");
    }

    const FLOOR: [[f64; 3]; 6] =
        [[-50.0, 3.0, -50.0], [-50.0, 3.0, 50.0], [50.0, 3.0, 50.0], [-50.0, 3.0, -50.0], [50.0, 3.0, 50.0], [50.0, 3.0, -50.0]];
    const UPRIGHT: [f32; 4] = [0.0, 0.0, 0.0, 1.0];

    #[test]
    fn a_body_sunk_into_a_tile_face_comes_up_through_it() {
        // A crate of a metre put in with most of it under a floor of two
        // triangles. Against a tile mesh the original turns every contact
        // to the face's front, so it is pushed up through the floor; ground
        // taken as it comes (the sea floor, a tile's objects) pushes it out
        // the shortest way, down, and it falls through.
        // Rapier's hook only: under Bullet a box wholly under a triangle
        // shell meets no triangle at all and falls either way
        // (`read_collisions.md` 4.2).
        if Space::new().is_bullet() {
            return;
        }
        let crate_ = hull(100.0, [0, 0, 0], [3, 3, 3], false);
        let mut ends = Vec::new();
        for front in [true, false] {
            let mut space = Space::new();
            if front {
                space.add_ground(&FLOOR);
            } else {
                space.add_ground_plain(&FLOOR);
            }
            let body = space.add_vehicle(&crate_, [0.0, 2.3, 0.0], UPRIGHT, false);
            let end = run(&mut space, body, &crate_, 300);
            ends.push(end.position[1]);
        }
        assert!((ends[0] - (3.125 - CONTACT_SLOP)).abs() < 0.03, "{ends:?}");
        assert!(ends[1] < 0.0, "{ends:?}");
    }

    #[test]
    fn a_ray_meets_the_ground_and_vehicles() {
        // Written for rapier's query pipeline; pinned to rapier so that
        // `SW_PHYSICS=bullet` does not choose for it.
        crate::space::with_backend(crate::space::Backend::Rapier, a_ray_meets_the_ground_and_vehicles_on_rapier);
    }

    fn a_ray_meets_the_ground_and_vehicles_on_rapier() {
        // A crate of a metre standing on a floor at height 3.
        let crate_ = hull(100.0, [0, 0, 0], [3, 3, 3], false);
        let mut space = Space::new();
        space.add_ground(&FLOOR);
        let body = space.add_vehicle(&crate_, [0.0, 3.125, 0.0], UPRIGHT, false);
        // A ray sees at once what was put in, without a step.
        assert_eq!(space.cast_ray([5.0, 5.0, 5.0], [0.0, -1.0, 0.0], 10.0, None).map(|hit| hit.body), Some(None));
        assert_eq!(space.cast_ray([0.375, 5.0, 0.375], [0.0, -1.0, 0.0], 10.0, None).map(|hit| hit.body), Some(Some(body)));
        space.step();
        let down = [0.0, -1.0, 0.0];
        // Beside the crate: the floor.
        let hit = space.cast_ray([5.0, 5.0, 5.0], down, 10.0, None).unwrap();
        assert!((hit.distance - 2.0).abs() < 1e-9 && hit.body.is_none() && hit.normal[1].abs() > 0.999, "{hit:?}");
        // Over it: its top, a metre above the floor.
        let hit = space.cast_ray([0.375, 5.0, 0.375], down, 10.0, None).unwrap();
        assert!((hit.distance - 1.0).abs() < 0.01 && hit.body == Some(body) && hit.normal[1] > 0.999, "{hit:?}");
        // Told to pass through the crate, the ray goes on to the floor.
        let hit = space.cast_ray([0.375, 5.0, 0.375], down, 10.0, Some(body)).unwrap();
        assert!((hit.distance - 2.0).abs() < 1e-9 && hit.body.is_none(), "{hit:?}");
        // No further than asked; the direction may be of any length, and
        // any way.
        assert_eq!(space.cast_ray([5.0, 5.0, 5.0], down, 1.9, None), None);
        let hit = space.cast_ray([5.0, 5.0, 5.0], [0.0, -7.0, 0.0], 10.0, None).unwrap();
        assert!((hit.distance - 2.0).abs() < 1e-9);
        let hit = space.cast_ray([5.0, 3.5, 0.375], [-1.0, 0.0, 0.0], 10.0, None).unwrap();
        assert!((hit.distance - 4.125).abs() < 0.01 && hit.body == Some(body) && hit.normal[0] > 0.999, "{hit:?}");
        assert_eq!(space.cast_ray([5.0, 5.0, 5.0], [0.0; 3], 10.0, None), None);
        // The sea is flat, at 0.
        assert!(space.under_water([3.0, -0.01, 3.0]) && !space.under_water([3.0, 0.01, 3.0]));
        assert_eq!(space.water_height(100.0, -100.0), 0.0);
    }

    /// `read_volumes_fluids.md` 2.4: bodies of 100, 2 and 0.5 t, as the
    /// vehicle's rule has them, and each body's water as it takes them.
    #[test]
    fn each_body_gets_its_mass_and_gravity_by_the_ratio_rule() {
        let (rule, _) = joint::mass_ratio(&[Some(100_000.0), Some(2000.0), Some(500.0)], &[]);
        let got = body_weights(&[100_000.0, 2000.0, 500.0], 1.0 / rule[0].1, rule[0].0);
        for (a, b) in got.iter().zip(&rule) {
            assert!((a.0 - b.0).abs() < 1e-6 && (a.1 - b.1).abs() < 1e-9, "{got:?} {rule:?}");
        }
        let want = [(97_560.0, 1.025), (2439.0, 0.82), (2439.0, 0.205)];
        for ((m, g), (wm, wg)) in got.iter().zip(want) {
            assert!((m - wm).abs() < 0.002 * wm && (g - wg).abs() < 0.002, "{got:?}");
        }
        // k per body: 20 for the heavy one, about 10.2 for the others.
        assert!((1000.0 / water_density(got[0].0) - 20.0).abs() < 1e-9 && (1000.0 / water_density(got[1].0) - 10.19).abs() < 0.01);
    }

    /// A push on a part's body (here the ball of a class-4 wheel, which
    /// step B pushes every tick) lasts one step as well: the library keeps
    /// a body's forces until they are taken off, and only the vehicles'
    /// pieces had theirs taken off. Before, every tick's tyre push stayed
    /// on the ball on top of all the earlier ones, and a braked drone on
    /// coaster wheels swung in growing loops at its spawn.
    #[test]
    fn a_push_on_a_part_acts_for_one_step() {
        let crate_ = hull(100.0, [0, 0, 0], [3, 3, 3], false);
        let mut space = Space::new();
        let body = space.add_vehicle(&crate_, [0.0, 500.0, 0.0], UPRIGHT, false);
        let frame = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let at = [0.0, -0.75, 0.0];
        let part = Part {
            centre: at,
            shape: Shape::Ball { radius: 0.2 },
            mass: 5.0,
            inertia: None,
            gravity: 1.0,
            friction: 1.0,
            spin_loss: 0.0,
            joint: JointSpec { slider: false, origins: [at, [0.0; 3]], axes: [frame, frame], limits: None },
            groups: None,
        };
        let (ball, _) = space.add_part(body, &part).unwrap();
        // 105 N along x at the ball's centre for one step: the crate and
        // the ball, 105 kg together, take 1/60 m/s along x.
        let centre = space.frame(ball).unwrap().centre;
        space.push(ball, [105.0, 0.0, 0.0], centre, Wake::Always);
        space.step();
        let momentum = |space: &Space| [body, ball].iter().map(|b| space.frame(*b).map_or(0.0, |f| f.mass * f.velocity[0])).sum::<f64>();
        let once = momentum(&space);
        for _ in 0..30 {
            space.step();
        }
        let later = momentum(&space);
        assert!((once - 105.0 / 60.0).abs() < 0.1 && (later - once).abs() < 0.05 * once, "{once} then {later}");
    }

    #[test]
    fn a_push_acts_for_one_step() {
        let crate_ = hull(100.0, [0, 0, 0], [3, 3, 3], false);
        let mut space = Space::new();
        let body = space.add_vehicle(&crate_, [0.0, 500.0, 0.0], UPRIGHT, false);
        // The gravity of its height, 500.375 m (`flight.md` 1.2), as
        // every body has it.
        let g = f64::from(crate::flight::air::body_gravity(500.375, [0.0; 3], 10.0));
        let weight = [0.0, 100.0 * g, 0.0];
        // Its weight, pushed up at its centre of mass: it hangs.
        for _ in 0..30 {
            let at = space.frame(body).unwrap().centre;
            space.push(body, weight, at, Wake::Always);
            space.step();
        }
        let hanging = space.frame(body).unwrap();
        assert_eq!((hanging.mass, hanging.rotation, hanging.asleep), (100.0, UPRIGHT, false));
        assert!(hanging.velocity[1].abs() < 1e-9 && (hanging.centre[1] - 500.375).abs() < 1e-9, "{hanging:?}");
        // Pushes add up: two halves hold it as well.
        for _ in 0..2 {
            space.push(body, [0.0, 50.0 * g, 0.0], hanging.centre, Wake::Always);
        }
        space.step();
        assert!(space.frame(body).unwrap().velocity[1].abs() < 1e-9);
        // Not pushed any more, it falls: a push lasts for one step. (The
        // air's damping of every body, a tenth a second for a hull at
        // `D` 0, takes 0.18 % of that.)
        space.step();
        let falling = space.frame(body).unwrap();
        assert!((falling.velocity[1] + g * STEP).abs() < 0.003 * g * STEP, "{falling:?}");
        // Pushed up a metre beside its centre of mass (along x), it also
        // turns (about z), and a place on it moves with the turning.
        let at = [falling.centre[0] + 1.0, falling.centre[1], falling.centre[2]];
        space.push(body, weight, at, Wake::Always);
        space.step();
        let turning = space.frame(body).unwrap();
        // 1000 N m on 100 / 12 * 2 kg m2, for a sixtieth of a second.
        assert!((turning.spin[2] - 1.0).abs() < 0.01 && turning.spin[0].abs() < 1e-9, "{turning:?}");
        let there = space.velocity_at(body, [turning.centre[0] + 1.0, turning.centre[1], turning.centre[2]]).unwrap();
        assert!((there[1] - turning.velocity[1] - turning.spin[2]).abs() < 1e-9, "{there:?}");
        // A push that is no number is not made.
        space.push(body, [f64::NAN, 0.0, 0.0], at, Wake::Always);
        space.push(body, weight, [0.0, f64::INFINITY, 0.0], Wake::Always);
        space.step();
        assert!(space.frame(body).unwrap().velocity.iter().all(|v| v.is_finite()));
        // What is fixed is not pushed, nor what is gone.
        let fixed = space.add_vehicle(&crate_, [9.0, 40.0, 9.0], UPRIGHT, true);
        space.push(fixed, weight, [9.0, 40.0, 9.0], Wake::Always);
        space.step();
        assert_eq!(space.motion(fixed, crate_.centre).unwrap().position, [9.0, 40.0, 9.0]);
        space.remove(body);
        space.push(body, weight, at, Wake::Always);
        space.step();
        assert_eq!((space.frame(body), space.velocity_at(body, at)), (None, None));
        // The next vehicle starts with nothing pushed on it. Held up by a
        // push that wakes on change, it comes to rest in the air - and
        // falls when the push ends, which is a change.
        let next = space.add_vehicle(&crate_, [0.0, 500.0, 0.0], UPRIGHT, false);
        for _ in 0..240 {
            space.push(next, weight, [0.375, 500.375, 0.375], Wake::OnChange);
            space.step();
        }
        let resting = space.frame(next).unwrap();
        assert!(resting.asleep && resting.centre[1] == 500.375, "{resting:?}");
        // Unless it is said that the push goes on unsaid.
        space.hold(next);
        for _ in 0..30 {
            space.step();
        }
        assert_eq!(space.frame(next), Some(resting));
        space.push(next, weight, [0.375, 500.375, 0.375], Wake::OnChange);
        space.step();
        assert!(space.frame(next).unwrap().asleep);
        space.step();
        let falling = space.frame(next).unwrap();
        assert!(!falling.asleep && (falling.velocity[1] + g * STEP).abs() < 0.003 * g * STEP, "{falling:?}");
    }

    #[test]
    fn a_body_at_rest_is_roused_only_by_a_push_that_has_changed() {
        let crate_ = hull(100.0, [0, 0, 0], [3, 3, 3], false);
        let mut space = Space::new();
        space.add_ground(&FLOOR);
        let body = space.add_vehicle(&crate_, [0.0, 3.2, 0.0], UPRIGHT, false);
        let rested = run(&mut space, body, &crate_, 600);
        assert!(rested.asleep);
        let at = space.frame(body).unwrap().centre;
        let pushed = |space: &mut Space, force: [f64; 3], wake: Wake, ticks: usize| {
            for _ in 0..ticks {
                space.push(body, force, at, wake);
                space.step();
            }
            space.motion(body, crate_.centre).unwrap()
        };
        // A push that never wakes is lost on it, however strong.
        assert_eq!(pushed(&mut space, [0.0, 5000.0, 0.0], Wake::Never, 10), rested);
        // One that wakes on change does not when it is small: 80 N on
        // 100 kg is 0.64 in the square, under 0.7.
        assert_eq!(pushed(&mut space, [80.0, 0.0, 0.0], Wake::OnChange, 10), rested);
        // 2000 N up is a change: it lifts the crate.
        let lifted = pushed(&mut space, [0.0, 2000.0, 0.0], Wake::OnChange, 10);
        assert!(!lifted.asleep && lifted.velocity[1] > 1.0, "{lifted:?}");
        // Left alone it comes to rest again; held by a push that stays
        // the same - less than its grip on the floor - it rests as well,
        // and stays at rest: what a vehicle standing on its springs does.
        let held = pushed(&mut space, [300.0, 0.0, 0.0], Wake::OnChange, 900);
        assert!(held.asleep && held.velocity.iter().all(|v| v.abs() < 0.01), "{held:?}");
        assert_eq!(pushed(&mut space, [300.0, 0.0, 0.0], Wake::OnChange, 60), held);
        // Until the push changes.
        let moved = pushed(&mut space, [300.0, 0.0, 1500.0], Wake::OnChange, 30);
        assert!(!moved.asleep && moved.position[2] > held.position[2] + 0.1, "{moved:?}");
        // And a push that always wakes, wakes.
        let mut space = Space::new();
        space.add_ground(&FLOOR);
        let body = space.add_vehicle(&crate_, [0.0, 3.2, 0.0], UPRIGHT, false);
        assert!(run(&mut space, body, &crate_, 600).asleep);
        space.push(body, [1.0, 0.0, 0.0], at, Wake::Always);
        space.step();
        assert!(!space.frame(body).unwrap().asleep);
    }

    #[test]
    fn ray_cast_wheels_are_slippery_balls_and_no_discs() {
        use crate::mass::WheelShape;
        // The cart that stands on its discs above, twice: once on discs,
        // once with the balls ray-cast wheels have in them.
        let solid: Vec<Solid> = (0..8).flat_map(|x| (0..12).map(move |z| Solid { position: [x, 0, z], shape: 0 })).collect();
        let wheels = [(-0.25, 0.25), (2.0, 0.25), (-0.25, 2.5), (2.0, 2.5)]
            .map(|(x, z)| WheelShape { centre: [x, 0.0, z], axle: [1.0, 0.0, 0.0], radius: 0.5, width: 0.25 })
            .to_vec();
        let cores: Vec<Core> = wheels.iter().map(|w| Core { centre: w.centre, radius: CORE_RADIUS as f32 * w.radius }).collect();
        let cart = Hull::of(&[BodyMass { mass: 400.0, centre: [0.875, 0.0, 1.375], solid, wheels, reserved: Vec::new(), displaced: None, skin: None, carried: Vec::new(), boxes: Vec::new(), turns: Vec::new() }]).unwrap();
        let mut space = Space::new();
        space.add_ground(&FLOOR);
        let on_discs = space.add_vehicle(&cart, [0.0, 4.0, 0.0], UPRIGHT, false);
        let on_balls = space.add_vehicle_with(&cart, [20.0, 4.0, 0.0], UPRIGHT, false, Wheels::Cores(&cores));
        let (discs, balls) = (run(&mut space, on_discs, &cart, 600), run(&mut space, on_balls, &cart, 1));
        // The axles 0.5 m above the floor on discs, 0.325 m on the balls,
        // both less the contact slop.
        assert!((discs.position[1] - (3.5 - CONTACT_SLOP)).abs() < 0.03 && (balls.position[1] - (3.325 - CONTACT_SLOP)).abs() < 0.03, "{discs:?} {balls:?}");
        // A ray down from a hub passes through the ball there to the
        // floor.
        let hub = [balls.position[0] - 0.25, balls.position[1], balls.position[2] + 0.25];
        let hit = space.cast_ray(hub, [0.0, -1.0, 0.0], 2.0, None).unwrap();
        assert!((hit.distance - (0.325 - CONTACT_SLOP)).abs() < 0.03 && hit.body.is_none(), "{hit:?}");
        // Pushed along with half their weight for half a second, the cart
        // on discs holds on to the floor; the one on balls slides, and
        // goes on sliding.
        for tick in 0..90 {
            for (body, at) in [(on_discs, discs.position), (on_balls, balls.position)] {
                if tick < 30 {
                    let centre = [at[0] + 0.875, at[1], at[2] + 1.375];
                    space.push(body, [0.0, 0.0, 2000.0], centre, Wake::Always);
                }
            }
            space.step();
        }
        let (discs, balls) = (space.motion(on_discs, cart.centre).unwrap(), space.motion(on_balls, cart.centre).unwrap());
        // (Slowed by the air's damping, a tenth a second.)
        assert!(discs.velocity[2].abs() < 0.05 && balls.velocity[2] > 2.0, "{discs:?} {balls:?}");
        // A vehicle without any ball stands on its hull; one with wheels
        // of both kinds on its discs, where it has them.
        let bare = space.add_vehicle_with(&cart, [-20.0, 4.0, 0.0], UPRIGHT, false, Wheels::Cores(&[]));
        let mixed = space.add_vehicle_with(&cart, [-20.0, 4.0, 20.0], UPRIGHT, false, Wheels::Mixed { discs: &[2, 3], cores: &cores[..2] });
        assert!((run(&mut space, bare, &cart, 600).position[1] - (3.125 - CONTACT_SLOP)).abs() < 0.03);
        let tilted = space.frame(mixed).unwrap();
        // Front on balls of 0.325 m, rear on discs of 0.5 m, 2.25 m apart.
        let nose_down = f64::from(tilted.rotation[0]).asin() * 2.0;
        assert!((nose_down.abs() - (0.175f64 / 2.25).asin()).abs() < 0.02, "{tilted:?}");
    }

    /// A weather whose wind turns a quarter more each 16 km along x: four
    /// texels a side, the second texture's red (the direction) 0, 64, 128,
    /// 192 by column; its strength the menu's 1 (40 m/s at sea level).
    fn turning_weather() -> crate::weather::Weather {
        let size = 4u32;
        let first = vec![0u8; (size * size * 4) as usize];
        let second: Vec<u8> = (0..size * size).flat_map(|i| [(i % size) as u8 * 64, 0, 0, 255]).collect();
        let noise = crate::weather::Noise::new(size, first, second).unwrap();
        let mut weather = crate::weather::Weather::new(Some(std::sync::Arc::new(noise)));
        weather.override_weather = true;
        weather.wind = 1.0;
        weather
    }

    /// `sub_1403CBAE0`: each body's wind is the weather's at the body's
    /// own frame, height and all, not the one at the world's origin; the
    /// faces' air pushes the body along it.
    #[test]
    fn each_body_feels_the_weathers_wind_where_it_is() {
        let weather = turning_weather();
        let here = [16_000.0, 50.0, 0.0];
        let wind = body_wind(&weather, here);
        let origin = body_wind(&weather, [0.0, 50.0, 0.0]);
        let thin = 40.0 * crate::flight::air::air(50.0) as f32;
        // Toward -x here (a quarter turn), toward +z at the origin; both
        // thinned by the air 50 m up.
        assert!((wind[0] + thin).abs() < 0.05 && wind[2].abs() < 0.5 && wind[1] == 0.0, "{wind:?}");
        assert!((origin[2] - thin).abs() < 1e-3 && origin[0].abs() < 1e-3, "{origin:?}");
        assert_eq!(weather.sample_with(here, true).wind, wind);
        let block = hull(2000.0, [0, 0, 0], [7, 3, 7], false);
        let felt = |space: &mut Space| {
            space.set_skin_forces(true);
            let body = space.add_vehicle(&block, here, [0.0, 0.0, 0.0, 1.0], false);
            space.step();
            space.skin_felt(body)[0].1
        };
        let mut space = Space::new();
        space.set_weather(Some(weather.clone()));
        assert_eq!(space.body_wind(here), Some(wind));
        let own = felt(&mut space);
        assert!(own[0] < 0.0 && own[0].abs() > 10.0 * own[2].abs(), "{own:?}");
        // The flat wind of the world's origin, as the server had it: the
        // push goes along +z instead.
        let mut flat = Space::new();
        let at_sea = weather.wind_at([0.0; 3]);
        flat.set_wind([at_sea[0], at_sea[2]]);
        assert_eq!(flat.body_wind(here), None);
        let origins = felt(&mut flat);
        assert!(origins[2] > 0.0 && origins[2].abs() > 10.0 * origins[0].abs(), "{origins:?}");
        // Of the same size: only the direction is the place's.
        let size = |f: [f64; 3]| (f[0] * f[0] + f[1] * f[1] + f[2] * f[2]).sqrt();
        assert!((size(own) / size(origins) - 1.0).abs() < 0.05, "{own:?} {origins:?}");
    }
}
