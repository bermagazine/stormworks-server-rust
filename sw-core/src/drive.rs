//! What makes a vehicle drive: the pieces between a seated player's keys
//! and a force on the vehicle's body.
//!
//! `reference/notes/drive_chain.md` is the reading of the original these
//! follow, formula by formula; the functions it was read from are named at
//! each piece. The chain is
//!
//! ```text
//! keys -> input block -> seat inputs        [`seat::feed`]      (character tick, sub_1403F2780)
//! step A  torque islands settle             [`torque::Net::solve`] (sub_1403DAC10, sub_1403DA9F0)
//! step B  seat: inputs -> outputs           [`seat::tick`]      (sub_14025A680)
//!         electric motor                    [`motor::tick`]     (sub_1403132A0)
//!         ray-cast wheel                    [`wheel::tick`]     (sub_1402BD050)
//!         rudder                            [`rudder::tick`]    (sub_1402F2810)
//!         propeller: the water it meets     [`propeller::inflow`] (sub_140252240)
//! step C  propeller: load and thrust        [`propeller::tick`] (sub_140252E50)
//!         links copy outputs to inputs      (the vehicle's logic)
//! physics step: the forces act for a sixtieth of a second
//! ```
//!
//! Each piece is a function over plain numbers: what a component is
//! (worked out once, when the vehicle is built), what it was a tick ago,
//! what comes in, and the body it sits on. Nothing here allocates or looks
//! anything up while a vehicle runs, and nothing knows of the logic or of
//! the physics library: the vehicle's logic is to call these in the order
//! above and hand the forces to [`crate::space::Space::push`]. How that
//! goes is shown by hand in `tests/drive.rs`, for a car and a boat.
//!
//! Nothing of the note has been compared with the running game: where a
//! sign or a direction decides which way a thing goes, it is in one named
//! constant or function here, said to be unverified, to be turned round
//! when the game shows otherwise.

pub mod ai;
pub mod attributes;
pub mod crank;
pub mod disc;
pub mod engine;
pub mod modular;
pub mod motor;
pub mod pad;
pub mod power;
pub mod propeller;
pub mod rudder;
pub mod seat;
pub mod shafts;
pub mod ski;
pub mod torque;
pub mod train;
pub mod wheel;

use crate::definition::VOXEL;
use crate::space::Wake;

/// A direction or a small distance: x, y, z in single precision, as the
/// original's component code has them.
pub type V3 = [f32; 3];

/// The game's settings the parts read in their ticks (the settings object
/// `sub_1401B2F70`, `reference/notes/read_drive_logic.md` 3.15), and the
/// server's space DLC (3.1, `cfg.dlc_space`). Whoever ticks the vehicles
/// gives them ([`train::Train::rules`]); a vehicle that is in no server
/// has [`Rules::default`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rules {
    /// `infinite_fuel` (settings+52): engines skip their fuel, air and
    /// exhaust.
    pub infinite_fuel: bool,
    /// `engine_overheating` (settings+53) and `vehicle_damage` (settings
    /// +74): an engine hotter than 115 degrees takes damage only with both.
    pub engine_overheating: bool,
    pub vehicle_damage: bool,
    /// The space DLC is active on the server.
    pub space_dlc: bool,
}

impl Default for Rules {
    /// Infinite fuel - the fluids that would feed an engine are not
    /// simulated, and this server runs with the setting - and the other
    /// settings as `server_config.xml` has them by default; no space DLC.
    fn default() -> Rules {
        Rules { infinite_fuel: true, engine_overheating: true, vehicle_damage: false, space_dlc: false }
    }
}

pub fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub fn scale(a: V3, by: f32) -> V3 {
    [a[0] * by, a[1] * by, a[2] * by]
}

pub fn dot(a: V3, b: V3) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

pub fn length(a: V3) -> f32 {
    dot(a, a).sqrt()
}

/// `a` made one long; nothing when it has no length.
pub fn unit(a: V3) -> V3 {
    let l = length(a);
    if l > 0.0 {
        scale(a, 1.0 / l)
    } else {
        [0.0; 3]
    }
}

/// `v` turned by `angle` (radians, right-handed) about `axis`, which is one
/// long.
pub fn turned(v: V3, axis: V3, angle: f32) -> V3 {
    let (s, c) = angle.sin_cos();
    add(add(scale(v, c), scale(cross(axis, v), s)), scale(axis, dot(axis, v) * (1.0 - c)))
}

/// `x` kept within `low` and `high` as the original keeps a part's input
/// there, `fminf(fmaxf(x, low), high)` (the motor's throttle,
/// `sub_1403132A0`; a rotor's or propeller's inputs, `sub_140252E50`): a
/// value that is no number - which a microprocessor's script can give -
/// comes out as `low`, where `f32::clamp` would pass it on and leave the
/// part pushing with no number at all.
pub fn bounded(x: f32, low: f32, high: f32) -> f32 {
    x.max(low).min(high)
}

/// A force no stronger than what gives the mass `m` the acceleration
/// `a_max`, its direction kept: what both of the original's force commands
/// do first (`sub_1400F8460`, `sub_1400F82C0`).
pub fn limited(force: V3, a_max: f32, m: f32) -> V3 {
    let (l, most) = (length(force), a_max * m);
    if l > most && l > 0.0 {
        scale(force, most / l)
    } else {
        force
    }
}

/// What is around a vehicle, as its parts ask for it: the seam between a
/// vehicle's logic and the world it moves in. The logic knows nothing of
/// the physics; whoever ticks it says what a wheel's ray meets and how
/// high the water stands.
pub trait Surroundings {
    /// What a ray from `from` along `direction` (of length one) meets
    /// within `length` metres, the vehicle itself not counted.
    fn ray(&self, from: [f64; 3], direction: V3, length: f32) -> Option<wheel::Contact>;
    /// How high the water stands at a place.
    fn water(&self, x: f64, z: f64) -> f64;
    /// Whether no water comes within a metre under a place, whatever
    /// [`Surroundings::water`] is there; `false` when that is not known.
    fn dry(&self, _at: [f64; 3]) -> bool {
        false
    }
    /// The patch of the sea over a body's box in the world, which its doors
    /// go by ([`crate::logic::flooding`]); `None` for one out of its reach.
    fn sea(&self, _low: [f64; 3], _high: [f64; 3]) -> Option<crate::waves::Patch> {
        None
    }
    /// What the sensors that look at the world ask of it
    /// ([`crate::logic::sensor`]); a world with nothing in it unless said.
    fn sensing(&self) -> &dyn crate::logic::sensor::Sensing {
        &crate::logic::sensor::Quiet
    }
}

/// Nothing around: no ground and no water. For a vehicle that is in no
/// world.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Nowhere;

impl Surroundings for Nowhere {
    fn ray(&self, _from: [f64; 3], _direction: V3, _length: f32) -> Option<wheel::Contact> {
        None
    }

    fn water(&self, _x: f64, _z: f64) -> f64 {
        f64::NEG_INFINITY
    }
}

/// The directions that were not checked against the game, as a vehicle's
/// parts are built with them: each 1 or -1, and to begin with the constant
/// of its piece. So that one that proves wrong can be turned round in a
/// running server ([`train::Train::flip`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Signs {
    /// [`wheel::RIM_DIRECTION`].
    pub drive: f32,
    /// [`wheel::STEER_DIRECTION`].
    pub steer: f32,
    /// [`propeller::THRUST_DIRECTION`].
    pub thrust: f32,
    /// [`rudder::TURN_DIRECTION`].
    pub rudder: f32,
}

impl Default for Signs {
    fn default() -> Signs {
        Signs { drive: wheel::RIM_DIRECTION, steer: wheel::STEER_DIRECTION, thrust: propeller::THRUST_DIRECTION, rudder: rudder::TURN_DIRECTION }
    }
}

impl Signs {
    /// The names `flip` knows them by.
    pub const NAMES: [&'static str; 4] = ["drive", "steer", "thrust", "rudder"];

    /// Turns one of them round; whether there is one of that name.
    pub fn flip(&mut self, name: &str) -> bool {
        let sign = match name {
            "drive" => &mut self.drive,
            "steer" => &mut self.steer,
            "thrust" => &mut self.thrust,
            "rudder" => &mut self.rudder,
            _ => return false,
        };
        *sign = -*sign;
        true
    }
}

/// The body a component sits on, as the pieces need it: where a point of
/// it is, how it is turned and how it moves. The point is the body's
/// centre of mass, or any other the components' places are counted from -
/// the origin of the vehicle's grid, for a vehicle that is simulated as
/// one body - as long as `velocity` is that point's.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BodyFrame {
    /// The point, in the world.
    pub centre: [f64; 3],
    /// The body's x, y and z axes, in the world.
    pub axes: [V3; 3],
    /// Metres a second, in the world.
    pub velocity: V3,
    /// Radians a second about the centre of mass, in the world.
    pub spin: V3,
    /// `M` of the original's component ticks: the mass of all bodies of
    /// the body's group together (`L+48`, filled by `sub_1403CF170`); for a
    /// vehicle of one body, its mass.
    pub mass: f32,
    /// The mass of the body itself after the mass-ratio rule (`obj+8`):
    /// what a wing's strength goes by (`read_aero.md` 5.1). The same as
    /// `mass` unless whoever makes the frame knows better.
    pub body_mass: f32,
    /// The gravity of the body itself (`obj+16`, `B+2380`): 10 times its
    /// share by the mass-ratio rule (`physics_overview.md` 2.2), what the
    /// weight of a compartment's contents goes by (`sub_14039C300`,
    /// 0x14039CAF3..). 10 unless whoever makes the frame knows better.
    pub gravity: f32,
    /// Whether the body is carried in a closed compartment of another
    /// (`body+5216`, as the last step found it): it then has no wind.
    pub carried: bool,
    /// The water around the body by its own water's task.
    pub waters: Waters,
    /// Where the body's centre of mass is from [`BodyFrame::centre`], in
    /// the world's directions: nothing when the frame stands at it. The
    /// server's frames stand at the origin of the vehicle's grid, so a part
    /// that pushes at the centre of mass or reads its velocity (`a5+120`,
    /// `a5+152` of the original's component ticks) goes by this.
    pub mass_centre: V3,
}

/// The water a body has around it (`B+1984`, made each tick by
/// `sub_1403EFF20`, v1.15.33), which its doors and fires go by.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Waters {
    /// The patch of the sea over its box.
    Patch,
    /// The level water of the compartment of another body it is carried in
    /// (`B+2008`, `B+2028`).
    Level(f32),
    /// None of its own, for a static vehicle's first body and one the water
    /// does not act on (`B+2384` 0): its doors ask the sea itself.
    Sea,
}

impl BodyFrame {
    /// `rotation` is x, y, z, w.
    pub fn new(centre: [f64; 3], rotation: [f32; 4], velocity: V3, spin: V3, mass: f32) -> BodyFrame {
        let [x, y, z, w] = rotation;
        let axes = [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y + z * w), 2.0 * (x * z - y * w)],
            [2.0 * (x * y - z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z + x * w)],
            [2.0 * (x * z + y * w), 2.0 * (y * z - x * w), 1.0 - 2.0 * (x * x + y * y)],
        ];
        BodyFrame { centre, axes, velocity, spin, mass, body_mass: mass, gravity: 10.0, carried: false, waters: Waters::Patch, mass_centre: [0.0; 3] }
    }

    /// How fast the centre of mass moves (the original's `a5+152`).
    pub fn mass_velocity(&self) -> V3 {
        self.velocity_at(self.mass_point())
    }

    /// [`BodyFrame::mass_centre`], or nothing for the comparisons' switch
    /// `old_frame_point` (`crate::space::backend::OLD_FRAME_POINT`).
    pub fn mass_point(&self) -> V3 {
        if crate::space::backend::off(crate::space::backend::OLD_FRAME_POINT) {
            [0.0; 3]
        } else {
            self.mass_centre
        }
    }

    /// How high the centre of mass is (the original's `a5+128`): by this
    /// the air is thin for the rockets, rotors and jets of the body,
    /// wherever on it they are.
    pub fn mass_height(&self) -> f64 {
        self.centre[1] + f64::from(self.mass_point()[1])
    }

    /// A direction of the body, in the world.
    pub fn turn(&self, v: V3) -> V3 {
        add(add(scale(self.axes[0], v[0]), scale(self.axes[1], v[1])), scale(self.axes[2], v[2]))
    }

    /// How fast the body moves at a place `rel` from its centre of mass
    /// (in the world's directions).
    pub fn velocity_at(&self, rel: V3) -> V3 {
        add(self.velocity, cross(self.spin, rel))
    }

    /// The place `rel` from the centre of mass, in the world.
    pub fn point(&self, rel: V3) -> [f64; 3] {
        [self.centre[0] + f64::from(rel[0]), self.centre[1] + f64::from(rel[1]), self.centre[2] + f64::from(rel[2])]
    }

    /// The body's wind (`body+5248`, the 10th argument of every
    /// component's tick): the weather's at the frame's point, less the
    /// shelter, none while the body is carried (`sub_1403CBAE0`,
    /// [`crate::space::Space::set_weather`]). The server's frames stand at
    /// the body's own frame, where the original samples it.
    pub fn wind(&self, world: &dyn crate::logic::sensor::Sensing) -> V3 {
        if self.carried {
            return [0.0; 3];
        }
        world.wind(self.centre).map(|w| w * (1.0 - crate::space::SHELTER))
    }
}

/// How a component sits in its body: what the original's component code
/// starts from (`drive_chain.md`, 5, "shared conventions").
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mount {
    /// The component's origin from the body's centre of mass, in metres:
    /// `0.25 * vp - com`.
    pub position: V3,
    /// The component's rotation `r` as it is written in a vehicle: what
    /// the definition's x axis becomes, then y, then z.
    pub rotation: [f32; 9],
    /// Which axes of the definition are mirrored (`t`): bit 0 x, 1 y, 2 z.
    pub mirror: u8,
}

impl Mount {
    /// `voxel`, `rotation` and `mirror` as a vehicle states them for the
    /// component; `centre` is the body's centre of mass from the origin of
    /// its grid.
    pub fn new(voxel: [i32; 3], rotation: [i32; 9], mirror: u8, centre: V3) -> Mount {
        Mount {
            position: [0, 1, 2].map(|i| voxel[i] as f32 * VOXEL - centre[i]),
            rotation: rotation.map(|v| v as f32),
            mirror,
        }
    }

    /// A direction of the component's definition, in the body.
    pub fn turn(&self, v: V3) -> V3 {
        let r = &self.rotation;
        [
            v[0] * r[0] + v[1] * r[3] + v[2] * r[6],
            v[0] * r[1] + v[1] * r[4] + v[2] * r[7],
            v[0] * r[2] + v[1] * r[5] + v[2] * r[8],
        ]
    }

    /// -1 for an axis of the definition that is mirrored, else 1.
    pub fn signs(&self) -> V3 {
        [1u8, 2, 4].map(|bit| if self.mirror & bit != 0 { -1.0 } else { 1.0 })
    }

    /// A vector of the definition as the component's mirrored copy of the
    /// definition has it (`sub_1402380A0(def, x, y, z)` multiplies each
    /// axis by its mirror sign: `force_dir` def+2080..2088, the blades'
    /// height def+2096, ...), not yet turned.
    pub fn mirror(&self, v: V3) -> V3 {
        let s = self.signs();
        [v[0] * s[0], v[1] * s[1], v[2] * s[2]]
    }

    pub fn mirrored(&self, axis: usize) -> bool {
        self.mirror & (1 << axis) != 0
    }
}

/// A force on a body for the physics step that follows, as the original
/// queues them: it acts for the whole sixtieth of a second.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Push {
    /// Newtons, in the world.
    pub force: V3,
    /// Where it acts, in the world.
    pub at: [f64; 3],
    /// Whether it rouses a body that has come to rest.
    pub wake: Wake,
}

/// Where a component gets its electricity from (`sub_140203BB0`).
pub trait Electricity {
    /// Asks for `amount`; returns the share of it that was there, 0 to 1.
    fn consume(&mut self, amount: f32) -> f32;
}

/// Electricity without end: the game's `infinite_batteries` setting, with
/// which the original answers 1 before it looks at any wiring. A vehicle's
/// own networks are [`power::Grid`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Infinite;

impl Electricity for Infinite {
    fn consume(&mut self, _amount: f32) -> f32 {
        1.0
    }
}

/// No electricity at all: a component that is not wired.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Unpowered;

impl Electricity for Unpowered {
    fn consume(&mut self, _amount: f32) -> f32 {
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The body's wind (`body+5248`) is the weather's at the frame's point,
    /// and none while the body is carried in another's compartment
    /// (`body+5224`, `sub_1403CBAE0`).
    #[test]
    fn a_carried_body_has_no_wind() {
        struct Gale;
        impl crate::logic::sensor::Sensing for Gale {
            fn wind(&self, at: [f64; 3]) -> V3 {
                [at[0] as f32, 0.0, 40.0]
            }
        }
        let frame = BodyFrame::new([3.0, 2.0, -1.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 500.0);
        assert_eq!(frame.wind(&Gale), [3.0, 0.0, 40.0]);
        assert_eq!(BodyFrame { carried: true, ..frame }.wind(&Gale), [0.0; 3]);
    }

    #[test]
    fn a_frame_turns_and_moves_as_its_body_does() {
        // A quarter turn about y: the body's z points along the world's x.
        let h = std::f32::consts::FRAC_1_SQRT_2;
        let frame = BodyFrame::new([10.0, 2.0, -3.0], [0.0, h, 0.0, h], [1.0, 0.0, 0.0], [0.0, 2.0, 0.0], 500.0);
        let close = |a: V3, b: V3| length(sub(a, b)) < 1e-5;
        assert!(close(frame.turn([0.0, 0.0, 1.0]), [1.0, 0.0, 0.0]), "{:?}", frame.axes);
        assert!(close(frame.turn([1.0, 0.0, 0.0]), [0.0, 0.0, -1.0]));
        assert!(close(frame.turn([0.0, 1.0, 0.0]), [0.0, 1.0, 0.0]));
        // Spinning about y at 2 rad/s: a place a metre along x moves along -z.
        assert!(close(frame.velocity_at([1.0, 0.0, 0.0]), [1.0, 0.0, -2.0]));
        assert_eq!(frame.point([0.5, 0.0, 0.0]), [10.5, 2.0, -3.0]);
    }

    #[test]
    fn a_mount_places_a_component_as_the_vehicle_states_it() {
        // The tractor's wheels state no rotation: the definition's y lies
        // along the body's -x, its z along -y.
        let mount = Mount::new([-1, 3, 8], crate::blueprint::DEFAULT_ROTATION, 2, [0.0, 0.75, 1.0]);
        assert_eq!(mount.position, [-0.25, 0.0, 1.0]);
        assert_eq!(mount.turn([0.0, 1.0, 0.0]), [-1.0, 0.0, 0.0]);
        assert_eq!(mount.turn([0.0, 0.0, 1.0]), [0.0, -1.0, 0.0]);
        assert_eq!(mount.signs(), [1.0, -1.0, 1.0]);
        assert!(mount.mirrored(1) && !mount.mirrored(0) && !mount.mirrored(2));
    }

    #[test]
    fn vectors_turn_the_right_handed_way() {
        // x turned a quarter about y comes to -z.
        let v = turned([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], std::f32::consts::FRAC_PI_2);
        assert!(length(sub(v, [0.0, 0.0, -1.0])) < 1e-6, "{v:?}");
        assert_eq!(cross([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]), [0.0, 0.0, 1.0]);
        assert_eq!(unit([0.0; 3]), [0.0; 3]);
        // A force is cut to what the mass allows, and keeps its direction.
        assert!(length(sub(limited([0.0, 300.0, 400.0], 2.0, 100.0), [0.0, 120.0, 160.0])) < 1e-3);
        assert_eq!(limited([0.0, 30.0, 40.0], 2.0, 100.0), [0.0, 30.0, 40.0]);
    }
}
