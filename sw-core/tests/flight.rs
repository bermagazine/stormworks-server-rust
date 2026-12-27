//! The pieces of `sw_core::flight` wired together by hand, without the
//! vehicle logic: a propeller plane, a helicopter and a solid rocket that
//! fly in a [`Space`].
//!
//! This is what the logic of a vehicle is to do with the pieces, in the
//! order `reference/notes/flight.md` (0, 8) gives:
//!
//! ```text
//! world step       the air on the hull's skin
//! step A           torque islands settle
//! step B           motors, wings and control surfaces, gyro, rocket nozzle
//!                  and fins, the rotors' inflow
//! step C           rotors and propellers; then the links carry outputs
//!                  to inputs
//! physics step     the forces act
//! ```
//!
//! and what the world is to do for every body, which [`Space`] does not do
//! yet and which is done here with forces from outside ([`Craft::world`]):
//! the gravity of the body's height in place of a flat 10 m/s2, and the
//! slowing of every body in the air.
//!
//! The plane is hand-built - the game has no propeller plane among its
//! presets: a tonne, a `motor_medium` and an `aircraft_propeller` in its
//! nose, two `wing_medium`, an elevator and two ailerons of
//! `control_surface_small`, a `rudder_surface`. The helicopter is a box of
//! 600 kg under a `large_rotor` on a `motor_large`, steered through a
//! gyro, and a lighter one under a `rotor_coaxial_small` with a
//! `tail_rotor`, as the game's own helicopter has them. The rocket is the
//! game's `missile_laser.xml` in what flies it: a small nozzle at a burn
//! rate of 0.6, fins, and five more fuel bodies in its island.
//!
//! What these tests show is that the pieces fit and that vehicles made of
//! them fly as the note's formulas say. Whether the game's own do the
//! same has not been compared.

use sw_core::drive::attributes::Attributes;
use sw_core::drive::motor::{self, MotorParams, MotorState};
use sw_core::drive::propeller::THRUST_DIRECTION;
use sw_core::drive::torque::Net;
use sw_core::drive::{dot, length, BodyFrame, Infinite, Mount, Push, V3};
use sw_core::flight::air::{self, Face};
use sw_core::flight::attributes::Attributes as Flight;
use sw_core::flight::gyro::{self, GyroInput, GyroParams, GyroState};
use sw_core::flight::rocket::{self, FinParams, FinState, Island, NozzleParams, NozzleState};
use sw_core::flight::rotor::{self, RotorParams, RotorState};
use sw_core::flight::surface::{self, SurfaceParams, SurfaceState};
use sw_core::flight::couple;
use sw_core::hull::Hull;
use sw_core::mass::{BodyMass, Solid};
use sw_core::space::{BodyId, Space, Wake, GRAVITY};

const MOTOR_MEDIUM: MotorParams = MotorParams { max_force: 60.0, magnitude: 1.1 };
const MOTOR_LARGE: MotorParams = MotorParams { max_force: 250.0, magnitude: 1.05 };
/// No wind: the port has no weather yet.
const CALM: V3 = [0.0; 3];
/// How high the test ground lies: clear of the sea.
const GROUND: f64 = 5.0;

/// A box of solid voxels.
fn block(lo: [i32; 3], hi: [i32; 3]) -> Vec<Solid> {
    let mut solid = Vec::new();
    for x in lo[0]..=hi[0] {
        for y in lo[1]..=hi[1] {
            for z in lo[2]..=hi[2] {
                solid.push(Solid { position: [x, y, z], shape: 0 });
            }
        }
    }
    solid
}

/// Flat ground, eight kilometres square.
fn with_ground() -> Space {
    let (far, y) = (4000.0, GROUND);
    let mut space = Space::new();
    let corners = [[-far, y, -far], [-far, y, far], [far, y, far], [-far, y, -far], [far, y, far], [far, y, -far]];
    assert_eq!(space.add_ground(&corners), 2);
    space
}

fn push(space: &mut Space, body: BodyId, pushes: &[Push]) {
    for p in pushes {
        space.push(body, p.force.map(f64::from), p.at, p.wake);
    }
}

/// A body in the space, with the skin of its hull.
struct Craft {
    body: BodyId,
    skin: Vec<Face>,
    length: f32,
}

impl Craft {
    /// A body of `mass` made of `solid`, its centre of mass at `centre`
    /// in its grid, put into the space with that centre at `at`.
    fn new(space: &mut Space, mass: f32, centre: [f32; 3], solid: Vec<Solid>, at: [f64; 3], rotation: [f32; 4]) -> Craft {
        let hull = Hull::of(&[BodyMass { mass, centre, solid, wheels: Vec::new(), reserved: Vec::new(), displaced: None, skin: None, carried: Vec::new(), boxes: Vec::new(), turns: Vec::new() }]).unwrap();
        let (skin, length) = air::skin(&hull, 4);
        // The space wants the place of the grid's origin.
        let turned = BodyFrame::new([0.0; 3], rotation, [0.0; 3], [0.0; 3], mass).turn(centre);
        let origin = [0, 1, 2].map(|i| at[i] - f64::from(turned[i]));
        Craft { body: space.add_vehicle(&hull, origin, rotation, false), skin, length }
    }

    fn frame(&self, space: &Space) -> BodyFrame {
        let f = space.frame(self.body).unwrap();
        BodyFrame::new(f.centre, f.rotation, f.velocity.map(|v| v as f32), f.spin.map(|v| v as f32), f.mass as f32)
    }

    /// What the world does to every body in the air, as forces for the
    /// step that follows. Of this the vehicle's logic is to do only the
    /// first - the air on the hull's skin; the other two are the world's
    /// own: the body's gravity, set anew after every step (here: what it
    /// is less than the space's 10 m/s2, as a lift), and the damping
    /// (here: what it takes of the speed in a step, as a force; of the
    /// spin the space takes its tenth a second already, and what is taken
    /// beyond that above 50 m/s is left out).
    fn world(&self, space: &mut Space, frame: &BodyFrame) {
        // The space puts the air on the skin itself when it works out the
        // skin's forces (`sw_core::space::SKIN_FORCES`), unless the air's
        // part of them is off (`sw_core::skin::AIR_ON_FACES`).
        let skin_by_hand = !space.skin_forces() || !sw_core::skin::air_on_faces();
        if let Some(felt) = air::hull(&self.skin, frame, CALM, self.length).filter(|_| skin_by_hand) {
            space.push(self.body, felt.force.map(f64::from), frame.centre, Wake::Never);
            push(space, self.body, &couple(felt.torque, frame, Wake::Never));
        }
        // The damping is the space's own now, for every body
        // (`sw_core::flight::air::damping`).
        let lighter = (GRAVITY - air::gravity(frame.centre[1], frame.velocity)) as f32 * frame.mass;
        space.push(self.body, [0.0, lighter, 0.0].map(f64::from), frame.centre, Wake::Never);
    }
}

fn height_of(space: &Space, at: [f64; 3]) -> f32 {
    (at[1] - space.water_height(at[0], at[2])) as f32
}

// ---------------------------------------------------------------------
// The plane.

/// Where the plane's centre of mass is in its grid: the middle of its
/// fuselage and of its wings.
const PLANE_CENTRE: [f32; 3] = [0.0, 0.5, 3.0];
const PLANE_MASS: f32 = 1000.0;

/// The game's wings and control surfaces (3.4): hinge along the part's
/// -z, the plate's normal along its -x.
fn plate(area: f32, wing: bool) -> Attributes {
    Attributes {
        rudder_surface_area: area,
        rudder_type: u32::from(wing),
        dynamic_min_rotation: -0.785398,
        dynamic_max_rotation: 0.785398,
        dynamic_rotation_axes: [0.0, 0.0, -1.0],
        dynamic_side_axis: [-1.0, 0.0, 0.0],
        ..Attributes::default()
    }
}

/// The game's air emitters (4.6).
fn emitter(name: &str) -> (u64, Attributes, Flight) {
    let (flags, force, speed, length, blades, efficiency) = match name {
        "aircraft_propeller" => (0x5, 70000.0, 3.0, 1.25, 0.02, 1.0),
        "tail_rotor" => (0x5, 4000.0, 1.0, 1.0, 0.01, 1.0),
        "large_rotor" => (0x2000_0001, 40000.0, 1.0, 4.0, 0.01, 1.25),
        "rotor_coaxial_small" => (0x4000_0001, 50000.0, 1.0, 4.0, 0.01, 1.25),
        other => panic!("{other}"),
    };
    let drive = Attributes {
        force_emitter_max_force: force,
        force_emitter_rotation_speed: speed,
        force_emitter_blade_physics_length: length,
        force_emitter_blade_efficiency: blades,
        force_emitter_efficiency: efficiency,
        force_dir: [0.0, 1.0, 0.0],
        ..Attributes::default()
    };
    (flags, drive, Flight { blade_mesh: true, ..Flight::default() })
}

/// A plane of a tonne: a fuselage of 1.25 x 1.25 x 6.25 m with a slab of
/// 8.25 x 1.75 m through it for its wings, +z its nose.
struct Plane {
    craft: Craft,
    /// Slot 0 the motor, slot 1 the propeller, on one island.
    net: Net,
    motor: MotorState,
    propeller: (RotorParams, RotorState),
    /// Left (-x) and right: `wing_medium`, lifting along the body's +y.
    wings: [(SurfaceParams, SurfaceState); 2],
    /// `control_surface_small`, hinge across the body, flap aft: one in
    /// the tail and one behind each wing tip, left and right.
    elevator: (SurfaceParams, SurfaceState),
    ailerons: [(SurfaceParams, SurfaceState); 2],
    /// `rudder_surface`, upright in the tail.
    rudder: (SurfaceParams, SurfaceState),
    /// What comes in over the links: the motor's throttle; the elevator's
    /// "Rotation"; the ailerons' - the right one's, the left one gets the
    /// opposite; the rudder's.
    throttle: f32,
    pitch: f32,
    roll: f32,
    yaw: f32,
    /// What the wings and surfaces pushed with in the last tick, upward,
    /// and the propeller along the plane's z.
    lift: f32,
    thrust: f32,
    /// The runway, in place of wheels: until the plane first goes
    /// [`LAUNCH`] m/s along its nose, a hand from outside carries its
    /// weight at its centre of mass. Then it is let go.
    hand: bool,
}

/// The speed at which the hand lets the plane go, in m/s.
const LAUNCH: f32 = 40.0;

impl Plane {
    /// The plane at rest in the air, level, its nose toward +z.
    fn new(space: &mut Space, at: [f64; 3]) -> Plane {
        let mut solid = block([-2, 0, 0], [2, 4, 24]);
        solid.extend(block([-16, 2, 9], [-3, 2, 15]));
        solid.extend(block([3, 2, 9], [16, 2, 15]));
        let craft = Craft::new(space, PLANE_MASS, PLANE_CENTRE, solid, at, [0.0, 0.0, 0.0, 1.0]);
        // The propeller in the nose, its y - the way it pushes - along +z.
        let (flags, drive, flight) = emitter("aircraft_propeller");
        let propeller = RotorParams::new(flags, &drive, &flight, 4, &Mount::new([0, 2, 25], [1, 0, 0, 0, 0, 1, 0, -1, 0], 0, PLANE_CENTRE));
        // A wing's x - the way it lifts - along +y, its z - its front -
        // along +z; its force acts half a metre along its y, which is the
        // body's -x. The right one is its mirror image.
        let lifting = [0, 1, 0, -1, 0, 0, 0, 0, 1];
        let wing = |x: i32, mirror: u8| (SurfaceParams::new(&plate(20.0, true), &Mount::new([x, 2, 12], lifting, mirror, PLANE_CENTRE)), SurfaceState::default());
        // A control surface's x - its plate's normal is against it -
        // along +y, its hinge (z) across the body, its flap (y) aft.
        let flap = [0, 1, 0, 0, 0, -1, -1, 0, 0];
        let surface = |voxel: [i32; 3]| (SurfaceParams::new(&plate(10.0, false), &Mount::new(voxel, flap, 0, PLANE_CENTRE)), SurfaceState::default());
        // The rudder's hinge (z) upright, its plate's normal across.
        let upright = [1, 0, 0, 0, 0, -1, 0, 1, 0];
        let rudder = (SurfaceParams::new(&plate(3.2, false), &Mount::new([0, 5, -1], upright, 0, PLANE_CENTRE)), SurfaceState::default());
        Plane {
            craft,
            net: Net::new(&[0, 0], 1),
            motor: MotorState::default(),
            // An aircraft propeller's blades are pitched fully by
            // themselves; its input can only take pitch off.
            propeller: (propeller, RotorState::new(1.0)),
            wings: [wing(-8, 0), wing(8, 2)],
            elevator: surface([0, 2, -1]),
            ailerons: [surface([-14, 2, 8]), surface([14, 2, 8])],
            rudder,
            throttle: 0.0,
            pitch: 0.0,
            roll: 0.0,
            yaw: 0.0,
            lift: 0.0,
            thrust: 0.0,
            hand: true,
        }
    }

    fn tick(&mut self, space: &mut Space) {
        let frame = self.craft.frame(space);
        self.craft.world(space, &frame);
        if self.hand {
            if dot(frame.velocity, frame.axes[2]) >= LAUNCH {
                self.hand = false;
            } else {
                let weight = air::gravity(frame.centre[1], frame.velocity) as f32 * frame.mass;
                space.push(self.craft.body, [0.0, f64::from(weight), 0.0], frame.centre, Wake::Never);
            }
        }
        // Step A.
        self.net.solve();
        // Step B.
        motor::tick(&MOTOR_MEDIUM, &mut self.motor, self.throttle, false, &mut self.net.slots[0], &mut Infinite);
        let body = self.craft.body;
        let mut lift = 0.0;
        let (pitch, roll, yaw) = (self.pitch, self.roll, self.yaw);
        let surfaces = self
            .wings
            .iter_mut()
            .map(|s| (s, 0.0))
            .chain([(&mut self.elevator, pitch)])
            .chain(self.ailerons.iter_mut().zip([-roll, roll]))
            .chain([(&mut self.rudder, yaw)]);
        for ((p, state), input) in surfaces {
            let height = height_of(space, surface::place(p, &frame));
            let forces = surface::tick(p, state, input, false, &frame, height, CALM, false, &mut Infinite);
            for one in forces.iter() {
                lift += one.force[1];
                space.push(body, one.force.map(f64::from), one.at, one.wake);
            }
        }
        self.lift = lift;
        let (p, state) = &mut self.propeller;
        rotor::inflow(p, state, &frame, CALM);
        // Step C. The propeller's "Collective" is not wired: full pitch.
        let height = height_of(space, rotor::place(p, &frame));
        let forces = rotor::tick(p, state, [0.0; 3], &frame, height, false, &mut self.net.slots[1]);
        self.thrust = forces.thrust().map_or(0.0, |one| dot(one.force, frame.axes[2]));
        push(space, body, forces.as_slice());
        space.step();
    }

    fn run(&mut self, space: &mut Space, ticks: usize) {
        for _ in 0..ticks {
            self.tick(space);
        }
    }

    /// Speed along its nose, speed upward, height, how far its nose
    /// points up and how far its right wing is down, in degrees.
    fn flight(&self, space: &Space) -> (f32, f32, f64, f32, f32) {
        let f = self.craft.frame(space);
        (dot(f.velocity, f.axes[2]), f.velocity[1], f.centre[1], f.axes[2][1].asin().to_degrees(), (-f.axes[0][1]).asin().to_degrees())
    }

    fn heading(&self, space: &Space) -> f32 {
        let f = self.craft.frame(space);
        f.axes[2][0].atan2(f.axes[2][2]).to_degrees()
    }
}

/// A plane held at rest in the air at 600 m with its throttle open and let
/// go at 40 m/s, after `seconds` of flying hands off.
fn airborne(seconds: usize) -> (Space, Plane) {
    let mut space = Space::new();
    let mut plane = Plane::new(&mut space, [0.0, 600.0, 0.0]);
    plane.throttle = 1.0;
    plane.run(&mut space, 60 * seconds);
    (space, plane)
}

#[test]
fn a_plane_gathers_speed_until_its_wings_carry_it() {
    let mut space = Space::new();
    let mut plane = Plane::new(&mut space, [0.0, 600.0, 0.0]);
    plane.throttle = 1.0;
    // Held up at rest, its propeller pulls it forward. The wings and
    // surfaces do nothing below 15 m/s. At 40 m/s it is let go.
    let (mut carried_from, mut released, mut lowest, mut pull) = (None, None, f64::MAX, 0.0);
    let mut seconds = Vec::new();
    for tick in 0..60 * 60 {
        plane.tick(&mut space);
        let frame = plane.craft.frame(&space);
        let speed = length(frame.velocity);
        if carried_from.is_none() && plane.lift != 0.0 {
            carried_from = Some((tick, speed));
        }
        if released.is_none() && !plane.hand {
            released = Some((tick, frame.centre[1]));
        }
        if tick == 59 {
            pull = plane.thrust;
        }
        if released.is_some() {
            lowest = lowest.min(frame.centre[1]);
        }
        if tick % 60 == 59 {
            seconds.push(plane.flight(&space));
        }
    }
    let (first, speed_then) = carried_from.unwrap();
    let (let_go, from) = released.unwrap();
    let at = |second: usize| seconds[second - 1];
    let brief = |seconds: &[(f32, f32, f64, f32, f32)]| seconds.iter().map(|s| format!("{:.1}/{:+.1}", s.0, s.1)).collect::<Vec<_>>().join(" ");
    eprintln!(
        "\nvehicle plane held at 600 m: wings first push after {first} ticks at {speed_then:.1} m/s; let go after {let_go} ticks at {from:.1} m, lowest after that {lowest:.1} m; m/s forward/upward after 1..8 s: {}",
        brief(&seconds[..8])
    );
    eprintln!(
        "\nvehicle plane after 10..60 s: {}; height {:.0} {:.0} {:.0} m at 20, 40, 60 s; nose up {:.1} deg, wing down {:.2} deg",
        brief(&[at(10), at(20), at(30), at(40), at(50), at(60)]),
        at(20).2,
        at(40).2,
        at(60).2,
        at(60).3,
        at(60).4
    );
    eprintln!(
        "\nvehicle plane: island {:.2} turns a second, thrust {pull:.0} N after 1 s and {:.0} N at speed, wings and surfaces lift {:.0} N of {:.0} N weight",
        plane.net.islands[0].rps,
        plane.thrust,
        plane.lift,
        PLANE_MASS * 10.0
    );
    // The first push of a wing comes as the plane passes 15 m/s.
    assert!(speed_then > 15.0 && speed_then < 16.5 && first > 20, "{first} {speed_then}");
    // It gathers speed along its nose (with the thrust as it is taken to
    // be); let go, its wings and its hull carry it: it does not come
    // down far - hands off, it glides down by less than a metre a
    // second.
    let forward = THRUST_DIRECTION;
    assert!(at(1).0 * forward > 8.0 && at(3).0 * forward > at(1).0 * forward + 10.0, "{seconds:?}");
    assert!(let_go < 60 * 10 && lowest > from - 100.0, "{let_go} {from} {lowest}");
    // In the end it flies at a steady speed and climbs steadily, upright,
    // its propeller pulling less than at rest. With the original's damping
    // of a hull (`D` 0, and so 0.1 a second at sea level: `read_aero.md`
    // 1.2) the air takes about 0.105 of the speed a second - half of the
    // 0.2 once taken - and the thrust left over goes into a climb of some
    // 25 m/s at 25-30 degrees nose up (55 m/s along the nose at 60 s).
    let (last, before) = (at(60), at(50));
    assert!((last.0 - before.0).abs() < 0.03 * last.0 && last.0 > 40.0 && last.0 < plane.thrust / (0.105 * PLANE_MASS) + 5.0, "{before:?} {last:?}");
    assert!(last.1 > 10.0 && last.1 < 40.0 && (last.1 - before.1).abs() < 3.0 && last.3.abs() < 40.0 && last.4.abs() < 3.0, "{before:?} {last:?}");
    assert!(plane.thrust > 5000.0 && plane.thrust < pull && plane.lift > 0.2 * PLANE_MASS * 10.0, "{} {pull} {}", plane.thrust, plane.lift);
}

#[test]
fn the_elevator_makes_the_plane_climb() {
    // The same flight three times over: hands off, and the elevator a
    // tenth of its way either way for five seconds.
    let pull = surface::TURN_DIRECTION;
    let fly = |stick: f32| {
        let (mut space, mut plane) = airborne(40);
        let before = plane.flight(&space);
        plane.pitch = stick;
        plane.run(&mut space, 300);
        let after = plane.flight(&space);
        (after.2 - before.2, after.1, after.3 - before.3, after.0, plane.elevator.1.rotation)
    };
    let (level, up, down) = (fly(0.0), fly(0.1 * pull), fly(-0.1 * pull));
    eprintln!(
        "\nvehicle plane in 5 s, elevator 0 / +0.1 / -0.1 (flap at {:.3} rad): height by {:.1} / {:.1} / {:.1} m, then rising at {:.1} / {:.1} / {:.1} m/s, nose up by {:.1} / {:.1} / {:.1} deg, speed {:.1} / {:.1} / {:.1} m/s",
        up.4, level.0, up.0, down.0, level.1, up.1, down.1, level.2, up.2, down.2, level.3, up.3, down.3
    );
    // The flap that swings its free end down pushes the tail down (with
    // the turn as it is taken to be): the nose comes up and the plane
    // climbs; the other way, it dives.
    assert!((up.4 - 0.1 * 0.785398 * pull).abs() < 1e-5);
    assert!(up.0 > level.0 + 10.0 && down.0 < level.0 - 10.0, "{level:?} {up:?} {down:?}");
    assert!(up.2 > level.2 + 2.0 && down.2 < level.2 - 2.0 && up.1 > level.1 + 2.0 && down.1 < level.1 - 2.0, "{level:?} {up:?} {down:?}");
}

#[test]
fn ailerons_roll_the_plane_and_the_rudder_turns_its_nose() {
    let turn = surface::TURN_DIRECTION;
    for stick in [0.1f32, -0.1] {
        let (mut space, mut plane) = airborne(40);
        let before = plane.flight(&space).4;
        plane.roll = stick;
        plane.run(&mut space, 30);
        let (rolled, rate) = (plane.flight(&space).4 - before, plane.craft.frame(&space).spin);
        eprintln!(
            "\nvehicle plane with ailerons at {stick} for half a second: right wing down by {rolled:.1} deg, flaps at {:.3} and {:.3} rad, turning at {:.2?} rad/s",
            plane.ailerons[0].1.rotation, plane.ailerons[1].1.rotation, rate
        );
        // Opposite signals: the two flaps go opposite ways, and the wing
        // whose flap pushes down goes down - the right one for a positive
        // signal (with the turn as it is taken to be).
        assert!((plane.ailerons[1].1.rotation - stick * 0.785398).abs() < 1e-5 && (plane.ailerons[0].1.rotation + stick * 0.785398).abs() < 1e-5);
        assert!(rolled * stick * turn > 0.2 && rolled.abs() < 80.0, "{rolled}");
        // Let go, it stops rolling.
        plane.roll = 0.0;
        plane.run(&mut space, 90);
        let frame = plane.craft.frame(&space);
        assert!(dot(frame.spin, frame.axes[2]).abs() < 0.1, "{:?}", frame.spin);
    }
    for pedal in [0.3f32, -0.3] {
        let (mut space, mut plane) = airborne(40);
        let before = plane.heading(&space);
        plane.yaw = pedal;
        plane.run(&mut space, 60);
        let turned = plane.heading(&space) - before;
        eprintln!("\nvehicle plane with the rudder at {pedal} for a second: nose toward +x by {turned:.1} deg, flap at {:.3} rad", plane.rudder.1.rotation);
        // A positive signal pushes the tail toward -x: the nose goes
        // toward +x.
        assert!(turned * pedal * turn > 0.5 && turned.abs() < 60.0, "{turned}");
    }
}

// ---------------------------------------------------------------------
// The helicopter.

const HELICOPTER_CENTRE: [f32; 3] = [0.0, 0.5, 1.25];

/// A helicopter: a cabin of 2.25 x 1.5 x 2.75 m with a tail boom of 3 m,
/// +z its nose, a rotor a metre and a half above its centre of mass.
struct Helicopter {
    craft: Craft,
    /// Slot 0 the main motor and slot 1 the rotor, on island 0; slots 2
    /// and 3 the tail's motor and rotor on island 1, for one that has
    /// them.
    net: Net,
    motors: [MotorState; 2],
    rotor: (RotorParams, RotorState),
    /// A `tail_rotor` of two blades at the end of the boom, pushing
    /// toward the body's -x.
    tail: Option<(RotorParams, RotorState)>,
    gyro: (GyroParams, GyroState),
    /// What the pilot asks of the gyro: roll, pitch, yaw, up or down.
    stick: GyroInput,
    /// The collective straight from the pilot's hand, for flying without
    /// the gyro's "Up/Down".
    collective: Option<f32>,
    /// What the links carried at the end of the last tick: the rotor's
    /// "Roll", "Pitch" and "Collective", the tail rotor's "Yaw".
    inputs: [f32; 3],
    yaw: f32,
    /// What the rotor pushed with in the last tick, along the body's y.
    thrust: f32,
}

impl Helicopter {
    /// The helicopter with its centre of mass at `at`, level. `coaxial`
    /// is one with the game's own kind of rotor: a `rotor_coaxial_small`
    /// of three blades, which twists it, and a tail rotor against that if
    /// `tail`.
    fn new(space: &mut Space, at: [f64; 3], mass: f32, coaxial: bool, tail: bool) -> Helicopter {
        let mut solid = block([-4, 0, 0], [4, 5, 10]);
        solid.extend(block([0, 3, -12], [0, 3, -1]));
        let craft = Craft::new(space, mass, HELICOPTER_CENTRE, solid, at, [0.0, 0.0, 0.0, 1.0]);
        let (flags, drive, flight) = emitter(if coaxial { "rotor_coaxial_small" } else { "large_rotor" });
        let rotor = RotorParams::new(flags, &drive, &flight, if coaxial { 3 } else { 4 }, &Mount::new([0, 8, 5], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0, HELICOPTER_CENTRE));
        let (flags, drive, flight) = emitter("tail_rotor");
        // Its y - the way it pushes - along the body's -x.
        let tail_rotor = RotorParams::new(flags, &drive, &flight, 2, &Mount::new([0, 3, -12], [0, 1, 0, -1, 0, 0, 0, 0, 1], 0, HELICOPTER_CENTRE));
        Helicopter {
            craft,
            net: Net::new(&[0, 0, 1, 1], 2),
            motors: [MotorState::default(); 2],
            // The rotor's blades are flat by themselves (`blade_pitch="0"`,
            // as on the game's helicopter): the collective is their pitch.
            rotor: (rotor, RotorState::new(0.0)),
            tail: tail.then(|| (tail_rotor, RotorState::new(0.0))),
            // The gains of the game's helicopter.
            gyro: (GyroParams { delta_damping: [0.2, 0.5, 0.5], throttle_min: 0.0, ..GyroParams::default() }, GyroState::default()),
            stick: GyroInput::default(),
            collective: None,
            inputs: [0.0; 3],
            yaw: 0.0,
            thrust: 0.0,
        }
    }

    fn tick(&mut self, space: &mut Space) {
        let frame = self.craft.frame(space);
        self.craft.world(space, &frame);
        let body = self.craft.body;
        // Step A.
        self.net.solve();
        // Step B. Both motors run at full throttle all the time.
        motor::tick(&MOTOR_LARGE, &mut self.motors[0], 1.0, false, &mut self.net.slots[0], &mut Infinite);
        gyro::tick(&self.gyro.0, &mut self.gyro.1, &self.stick, &frame, &mut Infinite);
        let (p, state) = &mut self.rotor;
        rotor::inflow(p, state, &frame, CALM);
        if let Some((p, state)) = &mut self.tail {
            motor::tick(&MOTOR_MEDIUM, &mut self.motors[1], 1.0, false, &mut self.net.slots[2], &mut Infinite);
            rotor::inflow(p, state, &frame, CALM);
        }
        // Step C.
        let (p, state) = &mut self.rotor;
        let height = height_of(space, rotor::place(p, &frame));
        let forces = rotor::tick(p, state, self.inputs, &frame, height, false, &mut self.net.slots[1]);
        self.thrust = forces.thrust().map_or(0.0, |one| dot(one.force, frame.axes[1]));
        push(space, body, forces.as_slice());
        if let Some((p, state)) = &mut self.tail {
            let height = height_of(space, rotor::place(p, &frame));
            let forces = rotor::tick(p, state, [self.yaw, 0.0, 0.0], &frame, height, false, &mut self.net.slots[3]);
            push(space, body, forces.as_slice());
        }
        // The links: the gyro's "Stabilised Roll", "Pitch" and "Up/Down"
        // to the rotor's "Roll", "Pitch" and "Collective", its
        // "Stabilised Yaw" to the tail rotor.
        let out = self.gyro.1.outputs;
        self.inputs = [out[0], out[1], self.collective.unwrap_or(out[3])];
        self.yaw = out[2];
        space.step();
    }

    fn run(&mut self, space: &mut Space, ticks: usize) {
        for _ in 0..ticks {
            self.tick(space);
        }
    }

}

/// The collective at which a rotor that pushes with `full` newtons at
/// full pitch carries `mass`: thrust goes by the square of the pitch.
fn hover_pitch(mass: f32, full: f32) -> f32 {
    (mass * 10.0 / full).sqrt()
}

/// What a `large_rotor` on a large motor pushes with at full pitch,
/// standing: 10.6 kN (flight.md 4.6).
const LARGE_ROTOR_FULL: f32 = 10_600.0;
/// And a `rotor_coaxial_small` of three blades: 6.4 kN.
const COAXIAL_FULL: f32 = 6400.0;

#[test]
fn a_helicopter_lifts_off_above_a_collective_threshold() {
    let mut results = Vec::new();
    for collective in [0.6f32, 0.7, 0.8, 0.9] {
        let mut space = with_ground();
        let mut helicopter = Helicopter::new(&mut space, [0.0, GROUND + 0.7, 0.0], 600.0, false, false);
        // Standing on the ground with flat blades while the rotor runs
        // up.
        helicopter.collective = Some(0.0);
        helicopter.run(&mut space, 180);
        let standing = helicopter.craft.frame(&space);
        helicopter.collective = Some(collective);
        helicopter.run(&mut space, 300);
        let frame = helicopter.craft.frame(&space);
        results.push((collective, helicopter.thrust, frame.centre[1] - standing.centre[1], frame.velocity[1], helicopter.net.islands[0].rps, standing.velocity[1]));
    }
    let threshold = hover_pitch(600.0, LARGE_ROTOR_FULL);
    eprintln!(
        "\nvehicle helicopter of 600 kg, collective / thrust N / m risen in 5 s / m/s: {}; rotor at {:.2} turns a second; thrust is weight at {threshold:.3}",
        results.iter().map(|r| format!("{:.1} / {:.0} / {:.2} / {:.2}", r.0, r.1, r.2, r.3)).collect::<Vec<_>>().join(", "),
        results[0].4
    );
    for (collective, thrust, risen, climbing, rps, resting) in results {
        assert!(resting.abs() < 0.05 && (rps - 19.88).abs() < 0.1, "{collective}: {resting} {rps}");
        if collective < threshold {
            // Thrust by the square of the pitch: less than the weight,
            // and it stays where it stands.
            assert!((thrust - LARGE_ROTOR_FULL * collective * collective).abs() < 0.04 * thrust, "{collective}: {thrust}");
            assert!(risen.abs() < 0.05 && climbing.abs() < 0.05, "{collective}: {risen}");
        } else {
            // More, and it rises - its rotor pushing a little less for
            // the air that now comes at it from above.
            assert!(risen > 0.5 && climbing > 0.2 && thrust > 5900.0 && thrust < LARGE_ROTOR_FULL * collective * collective * 1.02, "{collective}: {risen} {thrust}");
        }
    }
}

/// A helicopter let go at 100 m with its gyro holding it, after `seconds`.
fn hovering(seconds: usize, up_down: f32) -> (Space, Helicopter) {
    let mut space = Space::new();
    let mut helicopter = Helicopter::new(&mut space, [0.0, 100.0, 0.0], 600.0, false, false);
    helicopter.stick.up_down = up_down;
    helicopter.run(&mut space, 60 * seconds);
    (space, helicopter)
}

#[test]
fn a_helicopter_hovers_on_its_gyro() {
    // "Up/Down" at nothing: the gyro holds the speed at which half its
    // range is the pitch that carries the weight - a slow sinking.
    let (space, helicopter) = hovering(10, 0.0);
    let frame = helicopter.craft.frame(&space);
    let pitch = helicopter.inputs[2];
    let expected = hover_pitch(600.0, LARGE_ROTOR_FULL);
    eprintln!(
        "\nvehicle helicopter on its gyro, Up/Down 0: collective {pitch:.3} (weight at {expected:.3}), thrust {:.0} N, sinking at {:.2} m/s, {:.1} m lower after 10 s",
        helicopter.thrust,
        -frame.velocity[1],
        100.0 - frame.centre[1]
    );
    assert!((pitch - expected).abs() < 0.03 && (helicopter.thrust - 6000.0).abs() < 100.0, "{pitch} {}", helicopter.thrust);
    assert!((frame.velocity[1] - (1.0 - 2.0 * pitch)).abs() < 0.05, "{frame:?}");
    // Asked for just that much more, it stands in the air: level, where
    // it is, not turning.
    let hold = (2.0 * pitch - 1.0) / 10.0;
    let (mut space, mut helicopter) = hovering(10, hold);
    let before = helicopter.craft.frame(&space);
    helicopter.run(&mut space, 300);
    let frame = helicopter.craft.frame(&space);
    eprintln!(
        "\nvehicle helicopter on its gyro, Up/Down {hold:.4}: collective {:.3}, rising at {:.3} m/s, moved {:.2} m up and {:.2} m aside in 5 s, upright {:.4}, asleep {}",
        helicopter.inputs[2],
        frame.velocity[1],
        frame.centre[1] - before.centre[1],
        (frame.centre[0] - before.centre[0]).hypot(frame.centre[2] - before.centre[2]),
        frame.axes[1][1],
        space.frame(helicopter.craft.body).unwrap().asleep
    );
    assert!(frame.velocity[1].abs() < 0.1 && (frame.centre[1] - before.centre[1]).abs() < 0.5, "{frame:?}");
    assert!(frame.axes[1][1] > 0.999 && length(frame.spin) < 0.02 && (frame.centre[0] - before.centre[0]).abs() < 0.2 && (frame.centre[2] - before.centre[2]).abs() < 0.2);
    // And asked for more, it climbs at ten times that.
    let (space, helicopter) = hovering(10, hold + 0.3);
    let climbing = helicopter.craft.frame(&space).velocity[1];
    eprintln!("\nvehicle helicopter on its gyro, Up/Down {:.4}: rising at {climbing:.2} m/s", hold + 0.3);
    assert!((climbing - 3.0).abs() < 0.3, "{climbing}");
}

#[test]
fn cyclic_tilts_the_helicopter_and_it_goes_that_way() {
    let hold = (2.0 * hover_pitch(600.0, LARGE_ROTOR_FULL) - 1.0) / 10.0;
    // "Pitch" and "Roll" in turn, a fifth for a second, then let go -
    // while it climbs at half a metre a second. (A helicopter that hovers
    // quite still comes to rest in the space, as a body does in Bullet,
    // and the rotor's push wakes it again only when it changes by more
    // than the original's threshold: a fifth of the "Roll" stick through
    // the helicopter's gain of 0.2 does not.)
    const STICK: f32 = 0.2;
    let hold = hold + 0.05;
    for (axis, name) in [(2usize, "pitch"), (0, "roll")] {
        let (mut space, mut helicopter) = hovering(8, hold);
        let start = helicopter.craft.frame(&space);
        if axis == 2 {
            helicopter.stick.pitch = STICK;
        } else {
            helicopter.stick.roll = STICK;
        }
        helicopter.run(&mut space, 30);
        let turning = helicopter.craft.frame(&space).spin;
        helicopter.run(&mut space, 30);
        helicopter.stick = GyroInput { up_down: hold, ..GyroInput::default() };
        helicopter.run(&mut space, 240);
        let frame = helicopter.craft.frame(&space);
        let moved = [0, 1, 2].map(|i| (frame.centre[i] - start.centre[i]) as f32);
        let leaning = [frame.axes[1][0].asin().to_degrees(), frame.axes[1][2].asin().to_degrees()];
        eprintln!(
            "\nvehicle helicopter, {name} {STICK} for a second: turning at {turning:.2?} rad/s, then leaning {:.1} deg toward +x and {:.1} deg toward +z; 4 s on: moved {moved:.1?} m, going {:.1?} m/s",
            leaning[0], leaning[1], frame.velocity
        );
        // The gyro makes the input a rate of turning: "Pitch" about the
        // body's +x - its nose, +z, goes down - and "Roll" about its -z -
        // its +x side goes down (with the cyclic as it is taken to be).
        // It then leans, and goes the way it leans.
        let (rate, lean, sense) = if axis == 2 { (turning[0], leaning[1], rotor::CYCLIC_PITCH) } else { (-turning[2], leaning[0], rotor::CYCLIC_ROLL) };
        assert!((rate * sense - STICK).abs() < 0.05, "{name}: {turning:?}");
        assert!(lean * sense > 6.0 && lean * sense < 20.0, "{name}: {leaning:?}");
        assert!(moved[axis] * sense > 4.0 && frame.velocity[axis] * sense > 2.0 && moved[2 - axis].abs() < 0.5, "{name}: {moved:?}");
        // The gyro holds its speed along its own y, which now leans: it
        // climbs on, a little slower, or loses a little height.
        assert!(moved[1] > -5.0 && moved[1] < 3.0, "{name}: {moved:?}");
    }
}

#[test]
fn a_coaxial_rotor_twists_its_helicopter_and_a_tail_rotor_holds_it() {
    // A lighter one, 400 kg, under the game's own kind of main rotor.
    let fly = |tail: bool, pedal: f32| {
        let mut space = Space::new();
        let mut helicopter = Helicopter::new(&mut space, [0.0, 100.0, 0.0], 400.0, true, tail);
        let pitch = hover_pitch(400.0, COAXIAL_FULL);
        helicopter.stick = GyroInput { up_down: (2.0 * pitch - 1.0) / 10.0, yaw: pedal, ..GyroInput::default() };
        // Its rotor runs up from rest, and it sinks meanwhile: six
        // seconds for it to settle.
        helicopter.run(&mut space, 360);
        let frame = helicopter.craft.frame(&space);
        (dot(frame.spin, frame.axes[1]), helicopter.thrust, helicopter.inputs[2], helicopter.yaw, frame.velocity[1], frame.axes[1][1])
    };
    let free = fly(false, 0.0);
    let held = fly(true, 0.0);
    // With the gyro's gain of a half, the tail rotor's pitch is half the
    // turning that is left: the pilot's foot does the rest.
    let trimmed = fly(true, held.3);
    eprintln!(
        "\nvehicle coaxial helicopter of 400 kg after 6 s: collective {:.3}, thrust {:.0} N; turning about its y at {:.2} rad/s with no tail rotor, {:.2} with one on the gyro (pitch {:.2}), {:.3} with yaw asked at {:.2} (pitch {:.2}); upright {:.3} / {:.3} / {:.3}",
        held.2, held.1, free.0, held.0, held.3, trimmed.0, held.3, trimmed.3, free.5, held.5, trimmed.5
    );
    // The couple turns it against the rotor's +y (with the couple as it
    // is taken to be), faster and faster.
    let sense = rotor::COUPLE_DIRECTION;
    assert!(free.0 * sense < -3.0, "{free:?}");
    // The tail rotor on the gyro's "Stabilised Yaw" pushes against it,
    // and holds it to a slow turning; with the pilot's yaw, to nearly
    // none. On the gyro alone it carries its weight, upright.
    assert!(held.0 * sense < -0.2 && held.0.abs() < 0.5 * free.0.abs() && held.3 * sense > 0.3, "{held:?}");
    assert!((held.1 - 4000.0).abs() < 150.0 && held.4.abs() < 0.3 && held.5 > 0.98, "{held:?}");
    // Trimmed by the pilot's yaw the tail rotor pushes harder - sideways,
    // a little above the centre of mass, and nothing on this hand-built
    // helicopter leans it back - so it rolls over somewhat and sinks:
    // a pilot would hold that with the cyclic.
    assert!(trimmed.0.abs() < 0.35 * held.0.abs() && trimmed.5 > 0.9, "{trimmed:?}");
}

// ---------------------------------------------------------------------
// The rocket.

const MISSILE_CENTRE: [f32; 3] = [0.0, 0.0, 1.125];
const MISSILE_MASS: f32 = 60.0;
/// The parts of its island: the nozzle, the fins and five bodies. (The
/// game's missile has a sixth body behind a connector, which is taken
/// not to be coupled.)
const MISSILE_MEMBERS: usize = 7;

/// The game's `missile_laser.xml` in what flies it: a stick of ten
/// voxels - 2.5 m - and 60 kg, its nozzle at the tail (z = 0), its nose
/// toward +z.
struct Missile {
    craft: Craft,
    nozzle: (NozzleParams, NozzleState),
    fins: (FinParams, FinState),
    island: Island,
    /// What its "Trigger" gets.
    trigger: bool,
    /// The server's setting.
    space_dlc: bool,
    /// What the nozzle pushed with in the last tick along the missile's
    /// z, if it burnt; and the fuel's weight.
    thrust: Option<f32>,
    weight: f32,
}

impl Missile {
    /// The missile at rest in the air, pointing up.
    fn new(space: &mut Space, at: [f64; 3], space_dlc: bool) -> Missile {
        let h = std::f32::consts::FRAC_1_SQRT_2;
        let craft = Craft::new(space, MISSILE_MASS, MISSILE_CENTRE, block([0, 0, 0], [0, 0, 9]), at, [-h, 0.0, 0.0, h]);
        // Each part's y along the body's -z: the nozzle pushes against
        // its y, and the fins' plates stand along it.
        let lying = [1, 0, 0, 0, 0, -1, 0, 1, 0];
        let drive = Attributes { force_dir: [0.0, 1.0, 0.0], rudder_surface_area: 20.0, dynamic_min_rotation: -0.785398, dynamic_max_rotation: 0.785398, ..Attributes::default() };
        let flight = Flight { rocket_type: 0, ..Flight::default() };
        let nozzle = NozzleParams::new(&drive, &flight, 0.6, &Mount::new([0, 0, 0], lying, 0, MISSILE_CENTRE));
        let fins = FinParams::new(&drive, 0.5, &Mount::new([0, 0, 1], lying, 0, MISSILE_CENTRE));
        Missile {
            craft,
            nozzle: (nozzle, NozzleState::default()),
            fins: (fins, FinState::default()),
            // Every part is one voxel with `d0` and `d1` of 1.
            island: Island::new(1.0, [(1, 1); MISSILE_MEMBERS]),
            trigger: false,
            space_dlc,
            thrust: None,
            weight: 0.0,
        }
    }

    fn tick(&mut self, space: &mut Space) {
        let frame = self.craft.frame(space);
        self.craft.world(space, &frame);
        let body = self.craft.body;
        // Step B: the nozzle, the fuel's weight in every part of the
        // island, the fins. Nothing steers them: they keep it straight.
        let burn = rocket::nozzle(&self.nozzle.0, &mut self.nozzle.1, self.trigger, false, &mut self.island, &frame, self.space_dlc);
        self.thrust = burn.map(|one| dot(one.force, frame.axes[2]));
        push(space, body, burn.as_slice());
        self.weight = 0.0;
        for _ in 0..MISSILE_MEMBERS {
            // (All of them within a metre or two of the same height.)
            let weight = rocket::fuel_weight(&self.island, 1, frame.centre[1], [0.0; 3], &frame);
            self.weight += weight.map_or(0.0, |one| -one.force[1]);
            push(space, body, weight.as_slice());
        }
        let (p, state) = &mut self.fins;
        let height = height_of(space, frame.point(frame.turn(p.position)));
        let steadied = rocket::fins(p, state, [0.0; 2], false, &frame, height, CALM, false, &mut Infinite);
        push(space, body, steadied.as_slice());
        space.step();
    }
}

/// A missile after a tick: its speed along its nose, its height, its
/// thrust if it burnt, and how far its nose points up (1 is straight up).
type Flown = (f32, f64, Option<f32>, f32);

/// The missile's thrust at a burn rate of 0.6: 241 units a tick.
const MISSILE_THRUST: f32 = 14_460.0;

/// A missile let go at 200 m and lit after half a second: what it did in
/// each tick until `ticks`.
fn launch(space_dlc: bool, ticks: usize) -> (Missile, Space, Vec<Flown>) {
    let mut space = Space::new();
    let mut missile = Missile::new(&mut space, [0.0, 200.0, 0.0], space_dlc);
    let mut flown = Vec::new();
    for tick in 0..ticks {
        // "Trigger" for one tick is enough.
        missile.trigger = tick == 30;
        missile.tick(&mut space);
        let frame = missile.craft.frame(&space);
        flown.push((dot(frame.velocity, frame.axes[2]), frame.centre[1], missile.thrust, frame.axes[2][1]));
    }
    (missile, space, flown)
}

#[test]
fn a_rocket_burns_from_its_trigger_until_its_fuel_is_gone() {
    let (missile, space, flown) = launch(true, 900);
    let lit = flown.iter().position(|f| f.2.is_some()).unwrap();
    let burnt = flown.iter().filter(|f| f.2.is_some()).count();
    let out = lit + burnt;
    let fastest = flown.iter().map(|f| f.0).fold(0.0, f32::max);
    let frame = missile.craft.frame(&space);
    let full = |thrust: Option<f32>| thrust.is_some_and(|thrust| (thrust - MISSILE_THRUST).abs() < 1.0);
    eprintln!(
        "\nvehicle missile of {MISSILE_MASS} kg: lit at tick {lit} falling at {:.1} m/s, burning {burnt} ticks ({:.2} s) with {:.0} N; m/s after 0.1, 0.5, 1, 2, 4, 8 s of it: {:.0} {:.0} {:.0} {:.0} {:.0} {:.0}; fastest {fastest:.0} m/s",
        -flown[lit - 1].0,
        burnt as f32 / 60.0,
        flown[lit].2.unwrap(),
        flown[lit + 6].0,
        flown[lit + 30].0,
        flown[lit + 60].0,
        flown[lit + 120].0,
        flown[lit + 240].0,
        flown[lit + 480].0
    );
    eprintln!(
        "\nvehicle missile burnt out at {:.0} m going {:.0} m/s, nose up {:.4}; {:.0} m/s 2 s later; {:.0} m/s {:.1} s later at {:.0} m, nose up {:.3}",
        flown[out].1,
        flown[out].0,
        flown[out].3,
        flown[out + 120].0,
        flown[899].0,
        (899 - out) as f32 / 60.0,
        flown[899].1,
        frame.axes[2][1]
    );
    // Not lit, it falls: with the weight of its fuel, 10 N for each part
    // of the island, a little faster than a stone.
    assert!(lit == 30 && flown[29].0 < -4.9 && flown[29].1 < 199.0, "{lit} {:?}", flown[29]);
    // Lit by one tick of "Trigger", it burns 241 units a tick: 14 460 N
    // for 581 ticks, the last of them with what is left.
    assert!(flown[lit..out].iter().all(|f| f.2.is_some()) && flown[out..].iter().all(|f| f.2.is_none()));
    assert!(burnt == 581 && full(flown[lit].2) && full(flown[out - 2].2), "{burnt} {:?} {:?}", flown[lit], flown[out - 2]);
    assert!(flown[out - 1].2.unwrap() < 14_000.0 && missile.island.fuel_burned == 140_000 && missile.nozzle.1.triggered);
    assert_eq!((missile.nozzle.1.fuel_remaining, rocket::burning(&missile.nozzle.1, &missile.island), missile.weight), (0.0, None, 0.0));
    // It goes up along its nose at more than 200 m/s2 at first, and
    // straight; the air holds it to a top speed long before it burns
    // out; burnt out, it slows.
    assert!(flown[lit + 6].0 - flown[lit].0 > 18.0 && flown[lit + 60].0 > 100.0, "{:?}", &flown[lit..lit + 7]);
    assert!(fastest > 150.0 && (flown[out - 1].0 - flown[out - 120].0).abs() < 0.05 * fastest, "{fastest}");
    assert!(flown[out + 120].0 < 0.6 * flown[out].0 && flown[out].1 > 1000.0 && flown[out].3 > 0.99, "{:?}", flown[out]);
}

#[test]
fn without_the_space_dlc_a_rocket_weakens_as_it_climbs() {
    let (_, _, plain) = launch(false, 620);
    let (_, _, space_dlc) = launch(true, 620);
    // What the nozzle went by: the height the tick found the missile at,
    // and how far off straight it pointed.
    let thrusts = |flown: &[Flown]| [31usize, 150, 300, 450, 600].map(|tick| (flown[tick - 1].1, flown[tick].2.unwrap(), flown[tick].0));
    let (thin, full) = (thrusts(&plain), thrusts(&space_dlc));
    eprintln!("\nvehicle missile without the space DLC, height m / thrust N / speed m/s: {}", thin.map(|t| format!("{:.0} / {:.0} / {:.0}", t.0, t.1, t.2)).join(", "));
    eprintln!("\nvehicle missile with the space DLC, height m / thrust N / speed m/s: {}", full.map(|t| format!("{:.0} / {:.0} / {:.0}", t.0, t.1, t.2)).join(", "));
    // Without: 14 460 N times the air's thickness where the tick found
    // the missile. With: all of it, all the way.
    for (height, thrust, _) in thin {
        assert!((thrust - MISSILE_THRUST * air::air(height)).abs() < 1.0, "{height}: {thrust}");
    }
    assert!(full.iter().all(|t| (t.1 - MISSILE_THRUST).abs() < 1.0), "{full:?}");
    assert!(thin[4].1 < 0.9 * thin[0].1 && thin[4].0 > 1000.0, "{thin:?}");
    // The same fuel either way: both burn 581 ticks.
    let burnt = |flown: &[Flown]| flown.iter().filter(|f| f.2.is_some()).count();
    assert_eq!((burnt(&plain), burnt(&space_dlc)), (581, 581));
    // So the one with the DLC gets higher.
    assert!(full[4].0 > thin[4].0, "{full:?} {thin:?}");
}
