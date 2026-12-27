//! The pieces of `sw_core::drive` wired together by hand, without the
//! vehicle logic: a car and a boat that drive in a [`Space`].
//!
//! This is what the logic of a vehicle is to do with the pieces, in the
//! order `reference/notes/drive_chain.md` (7.1) gives:
//!
//! ```text
//! character tick   input block -> seat inputs
//! step A           torque islands settle
//! step B           seat, motors, wheels, rudder, the propeller's inflow
//! step C           the propeller; then the links carry outputs to inputs
//! physics step     the forces of step B and C act
//! ```
//!
//! The car is the game's tractor (`preset_tractor.xml`; 4.4, 7.2) in what
//! drives it: 576.5 kg, two `wheel_advanced_3_sus` in front and two
//! `wheel_advanced_5` behind, a `motor_small` for each axle on an island
//! of its own, a seat whose "Axis 2" (W / S) is the throttle of both
//! motors and whose "Axis 1" (A / D) steers the front wheels. The boat is
//! a closed box with a `motor_small`, a `propeller` and a `rudder`.
//!
//! What these tests show is that the pieces fit and that a vehicle made
//! of them rests, drives, turns and stops as the note's formulas say.
//! Whether the game's own vehicles do the same has not been compared.

use sw_core::blueprint::DEFAULT_ROTATION;
use sw_core::drive::attributes::Attributes;
use sw_core::drive::motor::{self, MotorParams, MotorState};
use sw_core::drive::propeller::{self, PropellerParams, PropellerState};
use sw_core::drive::rudder::{self, RudderParams, RudderState};
use sw_core::drive::seat::{self, button, InputBlock, SeatParams, SeatState};
use sw_core::drive::torque::Net;
use sw_core::drive::wheel::{self, Contact, WheelInput, WheelParams, WheelSettings, WheelState};
use sw_core::drive::{BodyFrame, Infinite, Mount, Push};
use sw_core::hull::Hull;
use sw_core::mass::{BodyMass, Solid};
use sw_core::space::{BodyId, Core, Space, Wheels, CORE_RADIUS};

/// How high the test ground lies: clear of the sea.
const GROUND: f64 = 5.0;

const MOTOR_SMALL: MotorParams = MotorParams { max_force: 2.0, magnitude: 1.2 };

/// A box of solid voxels.
fn block(lo: [i32; 3], hi: [i32; 3], shell: bool) -> Vec<Solid> {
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

fn frame_of(space: &Space, body: BodyId) -> BodyFrame {
    let f = space.frame(body).unwrap();
    BodyFrame::new(f.centre, f.rotation, f.velocity.map(|v| v as f32), f.spin.map(|v| v as f32), f.mass as f32)
}

fn push(space: &mut Space, body: BodyId, pushes: &[Push]) {
    for p in pushes {
        space.push(body, p.force.map(f64::from), p.at, p.wake);
    }
}

/// The tractor, as far as it drives.
struct Car {
    body: BodyId,
    /// What the player holds down.
    block: InputBlock,
    seat: (SeatParams, SeatState),
    /// Slots 0 to 2: the front motor and the front wheels, on island 0;
    /// 3 to 5: the rear motor and wheels, on island 1.
    net: Net,
    /// Front, rear.
    motors: [MotorState; 2],
    /// Front left, front right, rear left, rear right.
    wheels: [(WheelParams, WheelState); 4],
    /// What the links carried at the end of the last tick: the motors'
    /// throttle, the front wheels' steering, every wheel's brake.
    throttle: f32,
    steering: [f32; 2],
    brake: bool,
    /// What each wheel's traction pushed the car with in the last tick,
    /// along the car's z, in newtons.
    pull: [f32; 4],
}

const CAR_CENTRE: [f32; 3] = [0.0, 0.904, 1.1];
const CAR_MASS: f32 = 576.5;

impl Car {
    /// The car in `space`, the origin of its grid at `origin`.
    fn new(space: &mut Space, origin: [f64; 3]) -> Car {
        // A chassis between the wheels and a cab on it.
        let mut solid = block([-3, 3, -2], [3, 4, 10], false);
        solid.extend(block([-2, 5, 0], [2, 10, 4], false));
        let hull = Hull::of(&[BodyMass { mass: CAR_MASS, centre: CAR_CENTRE, solid, wheels: Vec::new(), reserved: Vec::new(), displaced: None, skin: None, carried: Vec::new(), boxes: Vec::new(), turns: Vec::new() }]).unwrap();

        let sus = Attributes { wheel_radius: 0.35, constraint_axis: 1, constraint_pos_parent: [0.0, 0.5, 0.0], ..Attributes::default() };
        let plain = Attributes { wheel_radius: 0.58, constraint_axis: 1, constraint_pos_parent: [0.0, 0.25, 0.0], ..Attributes::default() };
        let front = WheelSettings { wheel_size: 2.0, stiffness_factor: 0.8, damping_factor: 0.4, tire_type: 0, ..WheelSettings::default() };
        let rear = WheelSettings { wheel_size: 1.75, tire_type: 0, ..WheelSettings::default() };
        // The wheels on the +x side are the mirrored ones (`t="2"`).
        let wheel = |x: i32, z: i32, mass: f32, flags: u64, drive: &Attributes, settings: &WheelSettings| {
            let mount = Mount::new([x, 3, z], DEFAULT_ROTATION, if x > 0 { 2 } else { 0 }, CAR_CENTRE);
            let p = WheelParams::new(mass, flags, drive, settings, &mount);
            (p, WheelState::new(&p))
        };
        let wheels = [
            wheel(-1, 8, 15.0, 1, &sus, &front),
            wheel(1, 8, 15.0, 1, &sus, &front),
            wheel(-1, 0, 20.0, 0x80_0001, &plain, &rear),
            wheel(1, 0, 20.0, 0x80_0001, &plain, &rear),
        ];
        // No discs: the wheels are rays. In their place the ball each has
        // inside.
        let cores: Vec<Core> = wheels
            .iter()
            .map(|(p, _)| Core { centre: [0, 1, 2].map(|i| p.hub[i] + CAR_CENTRE[i]), radius: CORE_RADIUS as f32 * p.radius })
            .collect();
        let body = space.add_vehicle_with(&hull, origin, [0.0, 0.0, 0.0, 1.0], false, Wheels::Cores(&cores));
        // The tractor's seat: hotkey 1 is a push button; here it is the
        // brake of all four wheels.
        let seat = SeatParams { hotkey_push: 1, hotkey_toggle: 0, ..SeatParams::default() };
        Car {
            body,
            block: InputBlock::default(),
            seat: (seat, SeatState::default()),
            net: Net::new(&[0, 0, 0, 1, 1, 1], 2),
            motors: [MotorState::default(); 2],
            wheels,
            throttle: 0.0,
            steering: [0.0; 2],
            brake: false,
            pull: [0.0; 4],
        }
    }

    /// One tick of the car and of the world.
    fn tick(&mut self, space: &mut Space) {
        // The character's tick.
        seat::feed(&self.block, false, &mut self.seat.1.input);
        // Step A.
        self.net.solve();
        // Step B.
        seat::tick(&self.seat.0, &mut self.seat.1, true);
        for (axle, state) in self.motors.iter_mut().enumerate() {
            motor::tick(&MOTOR_SMALL, state, self.throttle, false, &mut self.net.slots[3 * axle], &mut Infinite);
        }
        let frame = frame_of(space, self.body);
        for (i, (p, state)) in self.wheels.iter_mut().enumerate() {
            // The rays pass through the car itself. The original's do
            // not, but what a wheel does on meeting its own body comes
            // to nothing there: spring and reaction act on the same body
            // at the same place.
            let met = wheel::rays(p, &frame).and_then(|rays| {
                let cast = |direction: [f32; 3]| {
                    let hit = space.cast_ray(rays.from, direction.map(f64::from), f64::from(rays.length), Some(self.body))?;
                    assert_eq!(hit.body, None, "nothing but ground is here");
                    Some(Contact { distance: hit.distance as f32, direction, velocity: [0.0; 3], mass: 0.0, ground: 1, place: None })
                };
                wheel::nearer(cast(rays.down), rays.plumb.and_then(cast))
            });
            let input = WheelInput { brake: self.brake, steering: if i < 2 { self.steering[i] } else { 0.0 }, ..WheelInput::default() };
            let slot = &mut self.net.slots[1 + i + i / 2];
            let forces = wheel::tick(p, state, &input, &frame, met.as_ref(), slot);
            // The traction is the last of a wheel's pushes.
            self.pull[i] = if met.is_some() { forces.on_body().last().map_or(0.0, |push| sw_core::drive::dot(push.force, frame.axes[2])) } else { 0.0 };
            push(space, self.body, forces.on_body());
        }
        // Step C: the links. "Axis 2" is the throttle of both motors;
        // "Axis 1" steers - the wheel that is not mirrored through an
        // inverting gate, as in the preset; hotkey 1 brakes.
        let seat = &self.seat.1;
        self.throttle = seat.output[1];
        self.steering = [-seat.output[0], seat.output[0]];
        self.brake = seat.hotkeys & 1 != 0;
        space.step();
    }

    fn run(&mut self, space: &mut Space, buttons: u64, ticks: usize) {
        self.block.buttons[0] = buttons;
        for _ in 0..ticks {
            self.tick(space);
        }
    }

    /// How fast the car goes along its own forward axis, its z.
    fn speed(&self, space: &Space) -> f32 {
        let f = frame_of(space, self.body);
        sw_core::drive::dot(f.velocity, f.axes[2])
    }
}

const HOTKEY_1: u64 = 1 << button::HOTKEY_SHIFT;

/// A car that has come to rest on the ground.
fn parked() -> (Space, Car) {
    let mut space = with_ground();
    let mut car = Car::new(&mut space, [0.0, GROUND, 0.0]);
    car.run(&mut space, 0, 300);
    (space, car)
}

#[test]
fn a_car_rests_on_its_ray_cast_wheels() {
    let (space, car) = parked();
    let f = space.frame(car.body).unwrap();
    let speed = f.velocity.iter().map(|v| v * v).sum::<f64>().sqrt();
    let [front, rear] = [0, 2].map(|i| car.wheels[i].1.hit_distance);
    let pitch = f64::from(frame_of(&space, car.body).axes[2][1]).asin().to_degrees();
    eprintln!(
        "vehicle car at rest: hubs {front:.3} m (front) and {rear:.3} m (rear) above the ground, centre of mass {:.3} m, nose up {pitch:.2} deg, speed {speed:.4} m/s, asleep {}",
        f.centre[1] - GROUND,
        f.asleep
    );
    assert!(speed < 0.02, "{f:?}");
    // 4.3: each spring gives its share of 10 m/s2. The centre of mass is
    // 1.1 m before the rear axle and 0.9 m behind the front one: 2.75
    // m/s2 for a front wheel, 2.25 for a rear one.
    let (front_p, rear_p) = (&car.wheels[0].0, &car.wheels[2].0);
    let front_rest = front_p.reach - 2.75 / (front_p.stiffness * 60.0);
    let rear_rest = rear_p.radius - 2.25 / 60.0;
    assert!((front - front_rest).abs() < 0.01 && (rear - rear_rest).abs() < 0.01, "{front} against {front_rest}, {rear} against {rear_rest}");
    // Left and right alike, and the car level but for the difference
    // between its axles.
    for pair in [[0, 1], [2, 3]] {
        assert!((car.wheels[pair[0]].1.hit_distance - car.wheels[pair[1]].1.hit_distance).abs() < 0.002);
    }
    assert!(pitch.abs() < 2.0 && frame_of(&space, car.body).axes[1][1] > 0.999);
    // On its springs: the balls inside the wheels are clear of the ground.
    for (p, state) in &car.wheels {
        assert!(state.hit_distance > CORE_RADIUS as f32 * p.radius + 0.1, "{state:?}");
    }
    // Nothing turns, nothing is steered.
    assert!(car.net.islands.iter().all(|island| island.rps.abs() < 0.01), "{:?}", car.net.islands);
}

#[test]
fn w_drives_the_car_forward_to_a_steady_speed() {
    let (mut space, mut car) = parked();
    let start = space.frame(car.body).unwrap().centre;
    let mut speeds = Vec::new();
    for _ in 0..30 {
        car.run(&mut space, button::UP, 60);
        speeds.push(car.speed(&space));
    }
    let f = space.frame(car.body).unwrap();
    eprintln!(
        "vehicle car under W, m/s after 1..6 s: {:.1?}; after 10, 20, 30 s: {:.1} {:.1} {:.1}; islands {:.2} and {:.2} turns a second, wheels pulling with {:.0?} N; {:.0} m gone, {:.2} m aside",
        &speeds[..6],
        speeds[9],
        speeds[19],
        speeds[29],
        car.net.islands[0].rps,
        car.net.islands[1].rps,
        car.pull,
        f.centre[2] - start[2],
        f.centre[0] - start[0]
    );
    // Forward is the car's +z (with the drive as it is taken to be).
    let forward = wheel::RIM_DIRECTION;
    assert!(speeds[0] * forward > 1.0, "{speeds:?}");
    // Faster and faster, until it is as fast as it gets.
    assert!(speeds.windows(2).take(3).all(|w| w[1] * forward > w[0] * forward + 0.5), "{speeds:?}");
    let last = speeds[29] * forward;
    assert!((speeds[23] * forward - last).abs() < 0.02 * last, "{speeds:?}");
    // No faster than the motors turn the larger wheels: 19.9 turns a
    // second on 0.674 m. And not slow.
    assert!(last > 20.0 && last < 19.9 * 2.0 * std::f32::consts::PI * 0.674, "{last}");
    // Straight ahead, upright, on its springs.
    assert!((f.centre[0] - start[0]).abs() < 1.0 && (f.centre[2] - start[2]) * f64::from(forward) > 500.0, "{f:?}");
    assert!(frame_of(&space, car.body).axes[1][1] > 0.99);
}

#[test]
fn steering_turns_the_car() {
    for (key, side) in [(button::RIGHT, 1.0f32), (button::LEFT, -1.0)] {
        let (mut space, mut car) = parked();
        car.run(&mut space, button::UP, 45);
        let before = car.speed(&space);
        car.run(&mut space, button::UP | key, 90);
        let frame = frame_of(&space, car.body);
        let f = space.frame(car.body).unwrap();
        let heading = f64::from(frame.axes[2][0]).atan2(f64::from(frame.axes[2][2])).to_degrees();
        eprintln!(
            "vehicle car steered with {}: heading {heading:.1} deg toward +x, {:.2} m aside, wheels at {:.2} rad, {before:.1} -> {:.1} m/s",
            if side > 0.0 { "D" } else { "A" },
            f.centre[0],
            car.wheels[0].1.steering_rotation,
            car.speed(&space)
        );
        // D turns the car toward its +x, A toward -x (with drive and
        // steering as they are taken to be), both front wheels alike.
        let toward = side * wheel::STEER_DIRECTION * wheel::RIM_DIRECTION;
        assert!(heading as f32 * toward > 10.0 && f.centre[0] as f32 * toward > 0.5, "{heading} {f:?}");
        assert_eq!(car.wheels[0].1.steering_rotation, car.wheels[1].1.steering_rotation);
        assert!(car.wheels[0].1.steering_rotation * side < -0.3);
        assert!(frame.axes[1][1] > 0.95, "it stays on its wheels: {frame:?}");
    }
}

#[test]
fn letting_go_slows_the_car_and_the_brake_stops_it() {
    let (mut space, mut car) = parked();
    car.run(&mut space, button::UP, 120);
    let (at, fast) = (space.frame(car.body).unwrap().centre[2], car.speed(&space));
    // Let go: the throttle falls back by a hundredth of itself a tick,
    // the motors turn freely, and every tyre takes a percent of its
    // wheel's speed a tick - which the ground then takes from the car,
    // as far as the islands, slow to follow, let it.
    let mut coasting = Vec::new();
    let mut pulls = Vec::new();
    for _ in 0..10 {
        car.run(&mut space, 0, 60);
        coasting.push(car.speed(&space));
        pulls.push(car.pull.iter().sum::<f32>());
    }
    let coasted = space.frame(car.body).unwrap().centre[2] - at;
    eprintln!("vehicle car let go at {fast:.1} m/s: after 1..10 s {coasting:.1?} m/s, pulled by {pulls:.0?} N, {coasted:.0} m on");
    let forward = wheel::RIM_DIRECTION;
    assert!(fast * forward > 5.0);
    // It goes on gathering speed while the throttle falls back, then
    // loses about a fifth of its speed each second.
    let most = coasting.iter().fold(0.0f32, |most, v| most.max(v * forward));
    assert!(coasting.windows(2).skip(3).all(|w| w[1] * forward < w[0] * forward - 0.1), "{coasting:?}");
    assert!(pulls[3..].iter().all(|pull| pull * forward < 0.0), "{pulls:?}");
    assert!(coasting[9] * forward < 0.3 * most && coasting[9] * forward > 0.0, "{coasting:?}");

    // The same with the brake: the wheels stand, the tyres slide.
    let (mut space, mut car) = parked();
    car.run(&mut space, button::UP, 120);
    let at = space.frame(car.body).unwrap().centre[2];
    let mut braking = Vec::new();
    for _ in 0..8 {
        car.run(&mut space, HOTKEY_1, 30);
        braking.push(car.speed(&space));
    }
    let stopped = space.frame(car.body).unwrap().centre;
    eprintln!("vehicle car braked at {fast:.1} m/s: after 0.5..4 s {braking:.2?} m/s, {:.1} m on", stopped[2] - at);
    assert!(car.wheels.iter().all(|(_, state)| state.is_on && state.rotation_speed == 0.0));
    assert!(braking[7].abs() < 0.02 && (stopped[2] - at).abs() < coasted.abs(), "{braking:?}");
    // Held: it stays where it stopped.
    car.run(&mut space, HOTKEY_1, 180);
    let held = space.frame(car.body).unwrap().centre;
    assert!((held[2] - stopped[2]).abs() < 0.02 && (held[0] - stopped[0]).abs() < 0.02, "{stopped:?} {held:?}");
}

/// A closed box of 2.25 x 1 x 4 m and 400 kg with a motor, a propeller
/// under its stern and a rudder behind that.
struct Boat {
    body: BodyId,
    /// Slot 0 the motor, slot 1 the propeller, on one island.
    net: Net,
    motor: MotorState,
    propeller: (PropellerParams, PropellerState),
    rudder: (RudderParams, RudderState),
    /// What comes in over the links: the motor's throttle, the rudder's
    /// "Rotation".
    throttle: f32,
    helm: f32,
    /// What the propeller pushed with in the last tick, along the boat's
    /// z; nothing when it pushed nothing.
    thrust: Option<f32>,
}

const BOAT_CENTRE: [f32; 3] = [1.0, 0.375, 1.875];

impl Boat {
    fn new(space: &mut Space, origin: [f64; 3]) -> Boat {
        let solid = block([0, 0, 0], [8, 3, 15], true);
        let hull = Hull::of(&[BodyMass { mass: 400.0, centre: BOAT_CENTRE, solid, wheels: Vec::new(), reserved: Vec::new(), displaced: None, skin: None, carried: Vec::new(), boxes: Vec::new(), turns: Vec::new() }]).unwrap();
        assert!((hull.volume() - 9.0).abs() < 1e-9);
        let body = space.add_vehicle(&hull, origin, [0.0, 0.0, 0.0, 1.0], false);
        // The game's `propeller`, its y along the boat's -z: it pushes
        // toward the bow.
        let drive = Attributes {
            force_emitter_max_force: 20000.0,
            force_emitter_blade_physics_length: 0.25,
            force_emitter_blade_efficiency: 0.075,
            force_emitter_default_pitch: 1.0,
            force_dir: [0.0, -1.0, 0.0],
            ..Attributes::default()
        };
        let p = PropellerParams::new(0x80003, &drive, 4, &Mount::new([4, 0, -1], [1, 0, 0, 0, 0, -1, 0, 1, 0], 0, BOAT_CENTRE));
        // The game's `rudder`, upright.
        let drive = Attributes {
            rudder_surface_area: 13.0,
            dynamic_min_rotation: -0.785398,
            dynamic_max_rotation: 0.785398,
            dynamic_rotation_axes: [0.0, 1.0, 0.0],
            dynamic_side_axis: [1.0, 0.0, 0.0],
            ..Attributes::default()
        };
        let r = RudderParams::new(&drive, &Mount::new([4, -2, -2], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0, BOAT_CENTRE));
        Boat {
            body,
            net: Net::new(&[0, 0], 1),
            motor: MotorState::default(),
            // A plain propeller's blades are pitched as its definition
            // says: fully.
            propeller: (p, PropellerState::new(1.0)),
            rudder: (r, RudderState::default()),
            throttle: 0.0,
            helm: 0.0,
            thrust: None,
        }
    }

    fn tick(&mut self, space: &mut Space) {
        // Step A.
        self.net.solve();
        // Step B.
        motor::tick(&MOTOR_SMALL, &mut self.motor, self.throttle, false, &mut self.net.slots[0], &mut Infinite);
        let frame = frame_of(space, self.body);
        let height_of = |at: [f64; 3]| (at[1] - space.water_height(at[0], at[2])) as f32;
        let (r, state) = &mut self.rudder;
        let height = height_of(rudder::place(r, &frame));
        let steer = rudder::tick(r, state, self.helm, false, &frame, height, false, &mut Infinite);
        let (p, state) = &mut self.propeller;
        propeller::inflow(p, state, &frame, [0.0; 3]);
        // Step C.
        let height = height_of(propeller::place(p, &frame));
        let thrust = propeller::tick(p, state, &frame, height, 1.0, false, &mut self.net.slots[1]);
        self.thrust = thrust.map(|push| sw_core::drive::dot(push.force, frame.axes[2]));
        push(space, self.body, steer.as_slice());
        push(space, self.body, thrust.as_slice());
        space.step();
    }

    fn run(&mut self, space: &mut Space, ticks: usize) {
        for _ in 0..ticks {
            self.tick(space);
        }
    }

    fn speed(&self, space: &Space) -> f32 {
        let f = frame_of(space, self.body);
        sw_core::drive::dot(f.velocity, f.axes[2])
    }
}

/// A boat that has settled in the water: in fifty seconds, since up and
/// down only the original's damping slows it (`space::DAMPING_IN_WATER`;
/// the drag on the faces of a hull is not worked out).
fn afloat() -> (Space, Boat) {
    let mut space = Space::new();
    let mut boat = Boat::new(&mut space, [0.0, 0.0, 0.0]);
    boat.run(&mut space, 3000);
    (space, boat)
}

#[test]
fn a_boat_is_driven_by_its_propeller_in_the_water() {
    let (mut space, mut boat) = afloat();
    let f = space.frame(boat.body).unwrap();
    // 400 kg on 9 m2 of water a tenth as heavy as water: 0.44 m deep.
    let draught = 0.125 + 0.375 - f.centre[1];
    assert!((draught - 400.0 / 900.0).abs() < 0.03 && boat.speed(&space).abs() < 0.02, "{f:?}");
    let start = f.centre;
    boat.throttle = 1.0;
    let mut speeds = Vec::new();
    let mut first = 0.0;
    for second in 0..20 {
        boat.run(&mut space, 60);
        speeds.push(boat.speed(&space));
        if second == 0 {
            first = boat.thrust.unwrap();
        }
    }
    let f = space.frame(boat.body).unwrap();
    let nose = f64::from(frame_of(&space, boat.body).axes[2][1]).asin().to_degrees();
    eprintln!(
        "boat under full throttle, m/s after 1..5 s: {:.2?}; after 10, 20 s: {:.2} {:.2}; island {:.2} turns a second, thrust {:.0} N after 1 s and {:.0} N at speed; {:.1} m gone, {:.2} m aside, nose up {nose:.1} deg",
        &speeds[..5],
        speeds[9],
        speeds[19],
        boat.net.islands[0].rps,
        first,
        boat.thrust.unwrap(),
        f.centre[2] - start[2],
        f.centre[0] - start[0]
    );
    // It gathers way toward its bow (with the thrust as it is taken to
    // be), and settles where the water takes what the propeller gives.
    let forward = propeller::THRUST_DIRECTION;
    assert!(speeds[0] * forward > 0.5 && speeds[2] * forward > speeds[0] * forward, "{speeds:?}");
    let last = speeds[19] * forward;
    assert!(last > 1.0 && (speeds[14] * forward - last).abs() < 0.05 * last, "{speeds:?}");
    // 5.2: no faster than the blades advance, 1.178 m a turn.
    assert!(last < 1.1781 * boat.net.islands[0].rps, "{last}");
    // It pushes toward the bow all the while; the motor and the propeller
    // turn together.
    assert!(first * forward > 0.0 && boat.thrust.unwrap() * forward > 0.0);
    assert_eq!(boat.motor.rotations_per_second, boat.net.islands[0].rps);
    // Straight, and still afloat the right way up.
    assert!((f.centre[0] - start[0]).abs() < 0.5 && frame_of(&space, boat.body).axes[1][1] > 0.9, "{f:?}");
}

#[test]
fn a_boat_lifted_out_of_the_water_is_not_driven() {
    // The same boat standing on the ground, five metres above the sea.
    let mut space = with_ground();
    let mut boat = Boat::new(&mut space, [0.0, GROUND + 0.2, 0.0]);
    boat.run(&mut space, 300);
    let start = space.frame(boat.body).unwrap().centre;
    boat.throttle = 1.0;
    let mut pushed = false;
    for _ in 0..600 {
        boat.tick(&mut space);
        pushed |= boat.thrust.is_some();
    }
    let f = space.frame(boat.body).unwrap();
    eprintln!(
        "boat out of the water under full throttle: island {:.2} turns a second, moved {:.4} m, speed {:.4} m/s",
        boat.net.islands[0].rps,
        f.centre[2] - start[2],
        boat.speed(&space)
    );
    // The propeller turns - faster than in the water, loaded ten times
    // less - and pushes nothing.
    assert!(!pushed);
    assert!((f.centre[2] - start[2]).abs() < 0.01 && boat.speed(&space).abs() < 0.01, "{f:?}");
    let (_, wet) = afloat_at_full_throttle();
    // (With the water on the hull's faces the boat runs faster and its
    // propeller less loaded than with the old stand-in drag: still slower
    // than out of the water.)
    assert!(boat.net.islands[0].rps.abs() > wet.abs() && boat.net.islands[0].rps.abs() < 19.9, "{} {wet}", boat.net.islands[0].rps);
}

/// The boat with the water's stand-in drag and with the original's forces
/// on its hull's faces (`sw_core::skin`): how it settles and how fast it
/// goes.
#[test]
fn a_boat_with_and_without_the_water_on_its_faces() {
    for on in [false, true] {
        let mut space = Space::new();
        space.set_skin_forces(on);
        let mut boat = Boat::new(&mut space, [0.0, 0.0, 0.0]);
        boat.run(&mut space, 600);
        let settled = space.frame(boat.body).unwrap();
        boat.throttle = 1.0;
        let mut speeds = Vec::new();
        for _ in 0..30 {
            boat.run(&mut space, 60);
            speeds.push(boat.speed(&space));
        }
        let nose = f64::from(frame_of(&space, boat.body).axes[2][1]).asin().to_degrees();
        eprintln!(
            "vehicle boat, skin forces {on}: still heaving {:.3} m/s after 10 s; under full throttle m/s after 1..5 s {:.2?}, after 10, 20, 30 s {:.2} {:.2} {:.2}; island {:.2} turns a second, nose up {nose:.1} deg",
            settled.velocity[1],
            &speeds[..5],
            speeds[9],
            speeds[19],
            speeds[29],
            boat.net.islands[0].rps
        );
        assert!(speeds.iter().all(|s| s.is_finite()) && (speeds[29] * propeller::THRUST_DIRECTION) > 1.0, "{speeds:?}");
    }
}

/// The speed of a boat in the water after ten seconds of full throttle,
/// and of its island.
fn afloat_at_full_throttle() -> (f32, f32) {
    let (mut space, mut boat) = afloat();
    boat.throttle = 1.0;
    boat.run(&mut space, 600);
    (boat.speed(&space), boat.net.islands[0].rps)
}

#[test]
fn a_rudder_turns_the_boat() {
    for helm in [1.0f32, -1.0] {
        let (mut space, mut boat) = afloat();
        boat.throttle = 1.0;
        boat.run(&mut space, 240);
        let body = boat.body;
        let heading_of = |space: &Space| {
            let frame = frame_of(space, body);
            f64::from(frame.axes[2][0]).atan2(f64::from(frame.axes[2][2])).to_degrees()
        };
        let before = heading_of(&space);
        boat.helm = helm;
        // The plate is over at once, and the boat comes round fast: a
        // second of it.
        let mut headings = Vec::new();
        for _ in 0..4 {
            boat.run(&mut space, 15);
            headings.push(heading_of(&space) - before);
        }
        let frame = frame_of(&space, boat.body);
        eprintln!(
            "boat with the rudder at {helm}: plate at {:.3} rad, heading {before:.2} deg before, then by {headings:.1?} deg toward +x in four quarters of a second, {:.2} m/s",
            boat.rudder.1.rotation,
            boat.speed(&space)
        );
        // A positive input pushes the stern toward +x and so the bow
        // toward -x (with the turn as it is taken to be, going ahead).
        let toward = -helm * rudder::TURN_DIRECTION * propeller::THRUST_DIRECTION;
        assert!(before.abs() < 3.0 && headings[1] as f32 * toward > 3.0 && headings[1].abs() < 170.0, "{headings:?}");
        assert!((boat.rudder.1.rotation - helm * 0.785398).abs() < 1e-5 && frame.axes[1][1] > 0.9);
    }
}
