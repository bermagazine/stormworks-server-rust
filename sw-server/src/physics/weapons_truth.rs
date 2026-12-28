//! The scenes the original server v1.15.33 was asked about on 2026-12-28
//! (`reference/notes/seekers_bombs_pads_flares.md` 5), run here with the
//! game's own definitions (`SW_GAME_ROM`; nothing is checked without them).
//! Places are given from `P`, as they were written down.

use super::Physics;
use crate::vehicle::{Definition, Vehicle};
use sw_core::definition::Catalog;
use sw_core::space::{with_backend, Backend};
use sw_core::weather::{Clock, Noise, Weather};
use sw_proto::object::{Body as ObjectBody, Bomb, Item, Object};
use sw_proto::Transform;

/// What the places are from: 375 m over where the player stood.
const P: [f64; 3] = [-56.565, 24.946 + 375.0, -0.520];

fn rom() -> Option<std::path::PathBuf> {
    let rom = std::env::var_os("SW_GAME_ROM").map(std::path::PathBuf::from);
    if rom.is_none() {
        eprintln!("SW_GAME_ROM is not set: nothing checked");
    }
    rom
}

fn part(d: &str, at: [i32; 3], turned: u8) -> String {
    let d = if d.is_empty() { String::new() } else { format!(" d=\"{d}\"") };
    let t = if turned == 0 { String::new() } else { format!(" t=\"{turned}\"") };
    format!("<c{d}{t}><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{}\" y=\"{}\" z=\"{}\"/></o></c>", at[0], at[1], at[2])
}

fn plate(x: i32, z: i32) -> String {
    (-x..=x).flat_map(|x| (-z..=z).map(move |z| part("", [x, 0, z], 0))).collect()
}

fn document(parts: &str, links: &str, fixed: bool) -> String {
    let fixed = if fixed { " is_static=\"true\"" } else { "" };
    format!("<vehicle data_version=\"3\" bodies_id=\"2\"{fixed}><authors/><bodies><body unique_id=\"1\"><components>{parts}</components></body></bodies><logic_node_links>{links}</logic_node_links></vehicle>")
}

struct Scene {
    physics: Physics,
    vehicles: Vec<Vehicle>,
    catalog: Catalog,
    tick: u32,
    /// The weather of the original's world, the seed of that world and how
    /// far its clock is ahead of `tick`.
    weather: Option<(Weather, u32, u32)>,
}

/// The clock of an asked world, each with a seed of its own: noon of the
/// month 5 at its first tick.
fn clock(seed: u32, elapsed: u32) -> Clock {
    Clock { elapsed, day_tick: 54_000 + elapsed, day_ticks: 108_000, month: 5, seed }
}

fn weather(rom: &std::path::Path) -> Weather {
    Weather::new(Some(std::sync::Arc::new(Noise::load(rom).expect("the weather's noise"))))
}

impl Scene {
    fn new(rom: &std::path::Path) -> Scene {
        Scene { physics: Physics::new(None, Vec::new()), vehicles: Vec::new(), catalog: Catalog::new(rom.join("data/definitions")), tick: 0, weather: None }
    }

    /// Puts a document at `at`, turned about x; gives the first vehicle's
    /// place in the list.
    fn put(&mut self, text: &str, at: [f64; 3], about_x: f32) -> usize {
        let first = self.vehicles.len();
        let transform = Transform { pos: [0, 1, 2].map(|k| P[k] + at[k]), rot: [(about_x / 2.0).sin(), 0.0, 0.0, (about_x / 2.0).cos()] };
        for mut definition in Definition::cut(text, Some(&mut self.catalog)).expect("a vehicle that reads") {
            let mut logic = definition.logic.take();
            logic.iter_mut().for_each(|l| l.set_infinite_batteries(true));
            let mut vehicle = Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(1 + self.vehicles.len() as u32) };
            assert!(self.physics.add(&mut vehicle));
            self.vehicles.push(vehicle);
        }
        first
    }

    fn run(&mut self, ticks: u32, loose: &mut [Object]) {
        for _ in 0..ticks {
            self.tick += 1;
            if let Some((weather, seed, ahead)) = &mut self.weather {
                weather.tick(clock(*seed, self.tick + *ahead));
                self.physics.board_mut().weather.clone_from(weather);
                self.physics.set_weather(Some(weather));
            }
            self.physics.tick_logic(&mut self.vehicles, self.tick);
            self.physics.keep_movables(loose);
            self.physics.hold_bombs(loose, &self.vehicles);
            self.physics.movables_tick(&self.vehicles);
            self.physics.step(&mut self.vehicles, self.tick);
        }
    }

    /// Where a vehicle's first body is, as `server.getVehiclePos` tells it.
    fn at(&self, vehicle: usize) -> [f64; 3] {
        let v = &self.vehicles[vehicle];
        let at = self.physics.body_world(v.id, 0, v.definition.centres[0], [0.0; 3]).expect("a body");
        [0, 1, 2].map(|k| at[k] - P[k])
    }
}

fn off(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt()
}

/// Two plates on a slope of 45 degrees: one stands on four plain blocks and
/// slides off, one on four friction pads and stays.
#[test]
fn friction_pads_hold_a_plate_on_a_slope_as_the_originals() {
    let Some(rom) = rom() else { return };
    with_backend(Backend::Bullet, || {
        let mut s = Scene::new(&rom);
        let turn = -std::f32::consts::FRAC_PI_4;
        let c = std::f64::consts::FRAC_1_SQRT_2;
        let on = |x: f64, y: f64, z: f64| [100.0 + x, c * (y + z), -100.0 + c * (z - y)];
        s.put(&document(&plate(12, 30), "", true), on(0.0, 0.0, 0.0), turn);
        let corners = [[-2, -1, -2], [2, -1, -2], [-2, -1, 2], [2, -1, 2]];
        let feet = |d: &str, turned| corners.iter().map(|at| part(d, *at, turned)).collect::<String>();
        let pads = s.put(&document(&(plate(2, 2) + &feet("friction_block", 2)), "", false), on(1.5, 0.51, -5.0), turn);
        let plain = s.put(&document(&(plate(2, 2) + &feet("", 0)), "", false), on(-1.5, 0.51, -5.0), turn);
        for _ in 0..10 {
            s.run(30, &mut []);
            eprintln!("pads: {:?} plain {:?}", s.at(pads), s.at(plain));
        }
        // 300 ticks and more after it was let go, the original's stood at:
        assert!(off(s.at(pads), [101.5009, -3.2667, -103.8487]) < 0.02, "{:?}", s.at(pads));
        assert!(s.at(plain)[1] < -20.0, "{:?}", s.at(plain));
    });
}

/// The pads' `grip_factor` on the same slope: a tenth of it holds the plate
/// too, and each settles in its own way. And pads on what moves: a plate
/// with pads on a sled that slides down the slope and off its end.
#[test]
fn friction_pads_grip_by_their_factor_and_hold_on_to_what_moves_as_the_originals() {
    let Some(rom) = rom() else { return };
    with_backend(Backend::Bullet, || {
        let mut s = Scene::new(&rom);
        let turn = -std::f32::consts::FRAC_PI_4;
        let c = std::f64::consts::FRAC_1_SQRT_2;
        let on = |across: f64, x: f64, y: f64, z: f64| [100.0 + x, c * (y + z), across + c * (z - y)];
        s.put(&document(&plate(12, 30), "", true), on(-100.0, 0.0, 0.0, 0.0), turn);
        s.put(&document(&plate(12, 30), "", true), on(-60.0, 0.0, 0.0, 0.0), turn);
        let corners = [[-2, -1, -2], [2, -1, -2], [-2, -1, 2], [2, -1, 2]];
        let padded = |grip: &str| {
            let feet: String = corners.iter().map(|at| part("friction_block", *at, 2).replace("<o ", &format!("<o grip_factor=\"{grip}\" "))).collect();
            document(&(plate(2, 2) + &feet), "", false)
        };
        let grips = [("0.1", -1.7), ("0.3", 0.0), ("3", 1.7)].map(|(grip, x)| s.put(&padded(grip), on(-100.0, x, 0.51, -5.0), turn));
        let feet: String = [[-4, -1, -4], [4, -1, -4], [-4, -1, 4], [4, -1, 4]].iter().map(|at| part("", *at, 0)).collect();
        let sled = s.put(&document(&(plate(4, 4) + &feet), "", false), on(-60.0, 0.0, 0.51, -5.0), turn);
        let rider = s.put(&padded("1"), on(-60.0, 0.0, 1.02, -5.0), turn);
        // The original's, so many ticks after they were let go.
        s.run(15, &mut []);
        for (g, seen) in grips.iter().zip([[98.2999, -3.2545, -103.8717], [100.0, -3.2572, -103.8595], [101.7, -3.2551, -103.8620]]) {
            assert!(off(s.at(*g), seen) < 0.002, "{:?}, not {seen:?}", s.at(*g));
        }
        for (under, over) in [
            ([100.0001, -3.4795, -64.0936], [99.9975, -3.1965, -64.4099]),
            ([99.9990, -4.1199, -64.7340], [99.9992, -3.8366, -65.0494]),
            ([99.9988, -5.4467, -65.6981], [99.9992, -5.2421, -66.0692]),
        ] {
            s.run(if s.tick == 15 { 15 } else { 30 }, &mut []);
            eprintln!("pads: {} ticks, sled {:.4?} {under:?}, on it {:.4?} {over:?}", s.tick, s.at(sled), s.at(rider));
            assert!(off(s.at(sled), under) < 0.02 && off(s.at(rider), over) < 0.02, "{} ticks: {:?} {:?}", s.tick, s.at(sled), s.at(rider));
        }
        s.run(200, &mut []);
        for (g, seen) in grips.iter().zip([[98.3000, -3.2605, -103.8425], [100.0004, -3.2664, -103.8484], [101.7008, -3.2666, -103.8486]]) {
            assert!(off(s.at(*g), seen) < 0.005, "{:?}, not {seen:?}", s.at(*g));
        }
    });
}

/// A bomb on the leaf of a sliding door goes with it as it opens and shuts;
/// one on another bomb stands with it, and falls with it.
#[test]
fn bombs_on_a_door_and_on_a_bomb_as_the_originals() {
    let Some(rom) = rom() else { return };
    with_backend(Backend::Bullet, || {
        let mut s = Scene::new(&rom);
        let link = |a: [i32; 3], b: [i32; 3], t: u8| {
            format!("<logic_node_link type=\"{t}\"><voxel_pos_0 x=\"{}\" y=\"{}\" z=\"{}\"/><voxel_pos_1 x=\"{}\" y=\"{}\" z=\"{}\"/></logic_node_link>", a[0], a[1], a[2], b[0], b[1], b[2])
        };
        let parts = (-2..4).map(|z| part("", [0, 0, z], 0)).collect::<String>()
            + &part("", [1, 0, 0], 0)
            + &part("", [1, 0, 1], 0)
            + &part("door", [0, 4, 0], 0)
            + &part("battery_small", [1, 1, 0], 0)
            + &part("button_toggle", [1, 1, 1], 0);
        let links = link([1, 1, 0], [0, 4, 0], 4) + &link([1, 1, 1], [0, 5, 0], 0);
        let door = s.put(&document(&parts, &links, true), [40.0, 0.0, -60.0], 0.0);
        s.put(&document(&plate(15, 15), "", true), [0.0, 0.0, -100.0], 0.0);
        let d = s.put(&document(&plate(2, 2), "", false), [0.0, 0.3, -100.0], 0.0);
        s.run(80, &mut []);
        let (door_id, d_id) = (s.vehicles[door].id, s.vehicles[d].id);
        let make = |id: i32, at: [f64; 16], on: (i32, i32, i32), offset: [f32; 3], voxel: Option<[i32; 3]>| {
            let bomb = Bomb { vehicle_id: on.0, body_id: on.1, unique_id: on.2, body_offset: offset, component: voxel.is_some(), component_voxel: voxel.unwrap_or_default() };
            Object::new(id, ObjectBody::Bomb { item: Item { item: 31, uses: 1, ..Item::EMPTY }, bomb }, at)
        };
        let moved = |mut m: [f64; 16], by: [f64; 3]| {
            for k in 0..3 {
                m[12 + k] += by[k];
            }
            m
        };
        let leaf = s.physics.door_leaf_frame(&s.vehicles, door_id, 0, [0, 4, 0]).expect("the door's leaf");
        let mut loose = vec![make(9, moved(leaf, [0.3, 0.0, 0.0]), (door_id as i32, 1, -1), [0.3, 0.0, 0.0], Some([0, 4, 0]))];
        let place = |s: &Scene, id| {
            let (t, _, _) = s.physics.movable_state(id).unwrap();
            [t[12] - P[0], t[13] - P[1], t[14] - P[2]]
        };
        let lies = s.at(d);
        loose.push(make(10, super::movables::matrix_of([0, 1, 2].map(|k| lies[k] + P[k] + [0.25, 0.5, 0.25][k]), [0.0, 0.0, 0.0, 1.0]), (d_id as i32, 1, -1), [0.25, 0.5, 0.25], None));
        s.run(30, &mut loose);
        let on = place(&s, 10);
        loose.push(make(11, super::movables::matrix_of([0, 1, 2].map(|k| on[k] + P[k] + [0.1, 0.5, 0.0][k]), [0.0, 0.0, 0.0, 1.0]), (-1, -1, 10), [0.1, 0.5, 0.0], None));
        s.run(30, &mut loose);
        let at = |s: &Scene, id, seen: [f64; 3], by: f64| assert!(off(place(s, id), seen) < by, "{id} at {}: {:?}, not {seen:?}", s.tick, place(s, id));
        at(&s, 9, [40.3000, 0.9998, -59.5000], 0.001);
        at(&s, 10, [0.2493, 0.6959, -99.7501], 0.001);
        at(&s, 11, [0.3490, 1.1959, -99.7503], 0.001);
        // Ticks from the button, and how far along the leaf was.
        s.vehicles[door].logic.as_mut().unwrap().press_on(0, [1, 1, 1], [0.0; 3], true, false);
        for (ticks, z) in [(6, -59.5832), (24, -59.9833), (12, -60.1833), (20, -60.2500)] {
            s.run(ticks, &mut loose);
            at(&s, 9, [40.3000, 0.9998, z], 0.002);
        }
        s.physics.remove(d_id);
        s.vehicles.remove(d);
        for (ticks, one, other) in [(3, 0.6821, 1.1821), (3, 0.6434, 1.1435), (94, 0.1980, 0.6981)] {
            s.run(ticks, &mut loose);
            at(&s, 10, [0.2470, one, -99.7505], 0.01);
            at(&s, 11, [0.3460, other, -99.7510], 0.01);
        }
        at(&s, 9, [40.3000, 0.9998, -60.2500], 0.001);
    });
}

/// A bomb put on a plate that lies on another, by the `unique_id` of its
/// body: it stays where it was put, and falls onto the plate below when its
/// own is gone.
#[test]
fn a_bomb_stays_on_a_vehicle_as_the_originals() {
    let Some(rom) = rom() else { return };
    with_backend(Backend::Bullet, || {
        let mut s = Scene::new(&rom);
        s.put(&document(&plate(15, 15), "", true), [0.0, 0.0, -100.0], 0.0);
        let d = s.put(&document(&plate(2, 2), "", false), [0.0, 0.3, -100.0], 0.0);
        s.run(80, &mut []);
        let lies = s.at(d);
        eprintln!("bombs: the plate lies at {lies:?}");
        assert!(off(lies, [0.0, 0.1960, -100.0]) < 0.01, "{lies:?}");
        let id = s.vehicles[d].id as i32;
        let bomb = |body| {
            let bomb = Bomb { vehicle_id: id, body_id: body, unique_id: -1, body_offset: [0.25, 1.5, 0.5], component: false, component_voxel: [0; 3] };
            let mut m = super::movables::matrix_of([0, 1, 2].map(|k| lies[k] + P[k] + [0.25, 1.5, 0.5][k]), [0.0, 0.0, 0.0, 1.0]);
            m[15] = 1.0;
            Object::new(9, ObjectBody::Bomb { item: Item { item: 31, uses: 1, ..Item::EMPTY }, bomb }, m)
        };
        let place = |s: &Scene| {
            let (t, _, _) = s.physics.movable_state(9).unwrap();
            [t[12] - P[0], t[13] - P[1], t[14] - P[2]]
        };
        let mut loose = vec![bomb(1)];
        s.run(100, &mut loose);
        eprintln!("bombs: on the plate at {:?}", place(&s));
        assert!(off(place(&s), [0.2490, 1.6960, -99.4997]) < 0.005, "{:?}", place(&s));
        s.physics.remove(id as u32);
        s.vehicles.remove(d);
        s.run(10, &mut loose);
        eprintln!("bombs: ten ticks after {:?}", place(&s));
        s.run(90, &mut loose);
        eprintln!("bombs: at rest at {:?}", place(&s));
        assert!(off(place(&s), [0.2484, 0.1980, -99.4994]) < 0.01, "{:?}", place(&s));
    });
}

/// The game's own `missile_laser.xml` fired with no beacon, at one 300 m
/// ahead, 11.6 m up and 15 m to a side, and at one to the other side, in the
/// wind the original's world had: it flies and turns as the original's did.
#[test]
fn the_games_laser_missile_flies_as_the_originals() {
    let Some(rom) = rom() else { return };
    let text = String::from_utf8_lossy(&std::fs::read(rom.join("data/preset_vehicles_advanced/missile_laser.xml")).unwrap()).into_owned();
    let flight = |beacon: Option<f64>, fired: u32| {
        with_backend(Backend::Bullet, || {
            let mut s = Scene::new(&rom);
            s.weather = Some((weather(&rom), 24_671, fired - 200));
            if let Some(x) = beacon {
                let link = |a: [i32; 3], b: [i32; 3], t: u8| {
                    format!("<logic_node_link type=\"{t}\"><voxel_pos_0 x=\"{}\" y=\"{}\" z=\"{}\"/><voxel_pos_1 x=\"{}\" y=\"{}\" z=\"{}\"/></logic_node_link>", a[0], a[1], a[2], b[0], b[1], b[2])
                };
                let parts: String = (-2..=2).map(|x| part("", [x, 0, 0], 0)).collect::<String>() + &part("laser_beacon", [0, 1, 0], 0) + &part("gate_bool_constant", [1, 1, 0], 0) + &part("battery_small", [-1, 1, 0], 0);
                let links = link([-1, 1, 0], [0, 1, 0], 4) + &link([1, 1, 0], [0, 1, 0], 0);
                s.put(&document(&parts, &links, true), [x, 12.0, 300.0], 0.0);
            }
            s.put(&document(&plate(15, 15), "", true), [-100.0, 0.0, 0.0], 0.0);
            let launcher = s.put(&text, [-100.0, 0.4, 0.0], 0.0);
            assert_eq!(s.vehicles.len(), launcher + 2, "the launcher and its missile");
            s.run(200, &mut []);
            let (body, voxel) = s.vehicles[launcher]
                .definition
                .component_plans
                .iter()
                .enumerate()
                .find_map(|(body, parts)| parts.iter().find(|c| c.custom_name.as_deref() == Some("Fire")).map(|c| (body as u32, c.position)))
                .expect("the button");
            s.vehicles[launcher].logic.as_mut().unwrap().press_on(body, voxel, [0.0; 3], true, false);
            let mut path = Vec::new();
            for tick in 1..80 {
                s.run(1, &mut []);
                if tick == 1 {
                    s.vehicles[launcher].logic.as_mut().unwrap().press_on(body, voxel, [0.0; 3], false, false);
                }
                // The original's button went down two ticks after the script
                // pressed it.
                if tick % 10 == 8 {
                    let v = &s.vehicles[launcher + 1];
                    let ahead = |z| s.physics.body_world(v.id, 0, v.definition.centres[0], [0.0, 0.0, z]).expect("a body");
                    let (o, f) = (ahead(0.0), ahead(1.0));
                    path.push((s.at(launcher + 1), [f[0] - o[0], f[1] - o[1]]));
                }
            }
            path
        })
    };
    // Every ten ticks from the button: the missile's place and its nose's x
    // and y.
    #[rustfmt::skip]
    let seen: [(&str, Option<f64>, u32, [([f64; 3], [f64; 2]); 8]); 3] = [
        ("no beacon", None, 804, [
                ([-100.0025, 1.3675, 1.8696], [-0.0003, 0.0016]),
                ([-100.0067, 1.0205, 8.6957], [0.0035, -0.0064]),
                ([-99.9956, 0.4153, 21.5101], [0.0223, -0.0704]),
                ([-99.8615, -0.7853, 40.0473], [0.0501, -0.1642]),
                ([-99.4524, -3.1280, 63.7571], [0.0556, -0.1611]),
                ([-98.7635, -6.5072, 91.9057], [0.0391, -0.1115]),
                ([-97.9279, -10.4740, 123.6422], [0.0414, -0.1459]),
                ([-96.9813, -15.0718, 158.0310], [0.0492, -0.1507]),
        ]),
        ("to +x", Some(-85.0), 1004, [
                ([-100.0029, 1.3675, 1.8698], [-0.0004, 0.0016]),
                ([-100.0078, 1.0196, 8.6958], [0.0045, -0.0045]),
                ([-99.9966, 0.4183, 21.5080], [0.0393, -0.0466]),
                ([-99.7765, -0.6481, 40.0403], [0.1195, -0.0889]),
                ([-98.8876, -2.4190, 63.7531], [0.1625, -0.0545]),
                ([-97.1031, -4.6464, 91.8913], [0.0743, -0.0116]),
                ([-95.0105, -7.0006, 123.6241], [-0.0144, -0.0332]),
                ([-93.2001, -9.5565, 158.0652], [0.0420, -0.0217]),
        ]),
        ("to -x", Some(-115.0), 1204, [
                ([-100.0019, 1.3674, 1.8691], [-0.0002, 0.0014]),
                ([-100.0043, 1.0183, 8.6950], [0.0028, -0.0048]),
                ([-99.9903, 0.4141, 21.5082], [0.0050, -0.0471]),
                ([-99.9427, -0.6580, 40.0477], [-0.0199, -0.0896]),
                ([-100.0095, -2.4388, 63.8069], [-0.0576, -0.0551]),
                ([-100.4140, -4.6779, 92.0548], [-0.0609, -0.0129]),
                ([-101.1489, -7.0476, 123.9038], [-0.0616, -0.0417]),
                ([-102.1653, -9.6586, 158.4321], [-0.0773, -0.0315]),
        ]),
    ];
    for (name, beacon, fired, original) in seen {
        let path = flight(beacon, fired);
        for (k, (ours, theirs)) in path.iter().zip(&original).enumerate() {
            eprintln!("missile {name}: {} ticks {:.3?} {:.4?}, the original's {:.3?} {:.4?}", 10 * (k + 1), ours.0, ours.1, theirs.0, theirs.1);
        }
        for (k, (ours, theirs)) in path.iter().zip(&original).enumerate() {
            let turned = (0..2).all(|i| (ours.1[i] - theirs.1[i]).abs() < 0.01);
            assert!(off(ours.0, theirs.0) < 0.1 && turned, "{name}, {} ticks: {ours:?}, not {theirs:?}", 10 * (k + 1));
        }
    }
}

/// A gun's flare with a parachute, in the wind the original's world had
/// there. How long its fuse was (120 to 144 ticks, drawn) is not known: the
/// one that fits the first place must fit all the others.
#[test]
fn a_flare_sinks_and_drifts_under_its_parachute_as_the_originals() {
    let Some(rom) = rom() else { return };
    let mut weather = weather(&rom);
    // Ticks of the world, and where it was.
    let seen = [
        (1044, [49.9639, -21.4345, -48.0457]),
        (1194, [49.6887, -32.8299, -46.5222]),
        (1364, [49.3716, -43.0388, -44.8230]),
        (1664, [48.8044, -60.8884, -41.8146]),
        (1964, [48.2156, -78.5308, -38.7903]),
        (2264, [47.5941, -95.9659, -35.7456]),
        (2564, [46.9282, -113.1933, -32.6760]),
        (2864, [46.2124, -130.2126, -29.5860]),
    ];
    let mut fly = |draw: u32, until: u32| {
        with_backend(Backend::Bullet, || {
            let mut physics = Physics::new(None, Vec::new());
            let m = super::movables::matrix_of([P[0] + 50.0, P[1], P[2] - 50.0], [0.0, 0.0, 0.0, 1.0]);
            let mut loose = vec![Object { flare_state: 2, flare_parachute: true, movable_velocity: [0.0, 0.0, 1.0], ..Object::new(1, ObjectBody::Other(62), m) }];
            let mut path = Vec::new();
            for tick in 907..=until {
                weather.tick(clock(3965, tick));
                physics.board_mut().weather.clone_from(&weather);
                physics.keep_movables(&loose);
                physics.movables_tick(&[]);
                physics.flares_tick(&mut loose, &mut || draw);
                physics.step(&mut [], tick);
                if seen.iter().any(|s| s.0 == tick) {
                    let at = physics.movable_state(1).unwrap().0;
                    path.push([at[12] - P[0], at[13] - P[1], at[14] - P[2]]);
                }
            }
            path
        })
    };
    let draws = (0..=24).map(|k| k * 0x7FFF / 24);
    let best = draws.map(|d| (off(fly(d, 1044)[0], seen[0].1), d)).min_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
    eprintln!("parachute: {best:?}");
    let path = fly(best.1, 2864);
    for (at, (tick, original)) in path.iter().zip(seen) {
        eprintln!("parachute: {tick} {at:.4?}, the original's {original:.4?}");
    }
    for (at, (tick, original)) in path.iter().zip(seen) {
        assert!(off(*at, original) < 0.05, "at {tick}: {at:?}, not {original:?}");
    }
}
