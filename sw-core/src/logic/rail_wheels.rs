//! Train wheel assemblies, class 36 (`c_scene_vehicle_component_train`,
//! vtable 0x140974330; `reference/notes/rails.md`): what the vehicle's
//! logic has of them, and the world's tick that holds them to the rails
//! ([`crate::rail`]).
//!
//! * The loader (`sub_1403C5B40`, per body) marks two of a body's wheels
//!   as bogies (`comp+864`): the one furthest along +z of the grid (the
//!   first of equals) and the one furthest along -z. Every wheel of the
//!   body names the first as its owner (`comp+856`): the rail axis, the
//!   power and the brake it goes by are the owner's. The same pass joins
//!   wheels through their `train` couplings into islands (`comp+936`,
//!   `sub_1403C5770`) that a train piston (class 53 type 10) on such a
//!   coupling drives.
//! * A bogie gets a box of its own in the world (`sub_140315CB0`): 1000 kg,
//!   half sizes (1.6, 0.225, 1.25), meeting nothing (group 1, mask 0),
//!   turned as the component, its middle the wheel's radius along the
//!   component's y from the component's origin, on a hinge to the body
//!   about the component's y with limits of +-0.314 rad ([`Bogie`]).
//! * The world's rail tick (`sub_1403D7990`, after every vehicle's logic,
//!   [`RailWheels::rail_tick`]) puts a bogie that stands on a rail onto
//!   it with a slider to the world (`sub_1403D90A0`, [`Wheel::slider`]),
//!   moves it from segment to segment as it rolls on, through junctions
//!   as their switches say, takes it off at a dead end and derails it on a
//!   curve taken too fast.
//! * Step A (`sub_140316540`) clears what the owner gathers; step B
//!   (`sub_140316550`, [`RailWheels::step_b`]) works out each wheel's spin
//!   from the speed along the rail, hands it to its torque slot or takes
//!   its island's, gathers into the owner how hard and how fast the wheels
//!   push along the rail, and brakes with a spring to an anchor; step C
//!   (`sub_1403180B0`, [`RailWheels::step_c`]) gives the owner's slider's
//!   motor what was gathered; the body tick (`sub_1403AAAE0`) turns the
//!   islands ([`RailWheels::settle`]).
//!
//! The sparks, the wheels' sound and the drawn angle beyond `comp+904` are
//! the client's and are not made here.

use crate::blueprint::{BodyPlan, ComponentPlan};
use crate::definition::{ComponentDefinition, VOXEL};
use crate::drive::torque::Net;
use crate::drive::{BodyFrame, Push};
use crate::rail::Rails;
use crate::space::Wake;

/// The torque slot a wheel proposes its spin to with this weight: the
/// definition's `force_emitter_max_force` (`def+2072`, 0x1403165F9).
/// Half sizes of a bogie's box and its mass (`sub_140315CB0`:
/// 0x3FCCCCCD, 0x3E666666, 1.25; 1000.0).
pub const BOGIE_HALF: [f32; 3] = [1.6, 0.225, 1.25];
pub const BOGIE_MASS: f32 = 1000.0;
/// Bullet's collision group of the box and what it meets: none
/// (`sub_1400F5670(.., 1, 0, 0, 0)`).
pub const BOGIE_GROUPS: (u32, u32) = (1, 0);
/// The hinge's limits (`sub_1400F9540(.., -0.31415927, 0.31415927)`).
pub const BOGIE_LIMIT: f32 = 0.314_159_27;
/// How far from a rail's node, in metres along it, a bogie has left it
/// (0x1403D7E59, 0x1403D7E7A).
const PAST: f32 = 0.1;
/// The ticks a derailed bogie waits before it looks for a rail again.
const DERAIL_WAIT: u32 = 120;

/// What a wheel is made of: its definition's numbers and how it sits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Params {
    /// `wheel_radius` (`def+2148`).
    pub radius: f32,
    /// `wheel_suspension_height` (`def+2132`): how far below the bogie's
    /// middle, along its y, the rail runs.
    pub suspension: f32,
    /// `force_emitter_max_force` (`def+2072`).
    pub weight: f32,
    /// The component's rotation (`comp+48`, as the vehicle writes `r`) and
    /// which of its definition's axes are mirrored (`def+64`).
    pub rotation: [i32; 9],
    pub mirror: u8,
    /// Its voxel (`comp+24`).
    pub voxel: [i32; 3],
    /// Its body's centre of mass from the origin of the grid, in metres.
    pub com: [f32; 3],
}

impl Params {
    pub fn of(definition: &ComponentDefinition, component: &ComponentPlan) -> Params {
        Params {
            radius: definition.drive.wheel_radius,
            suspension: definition.drive.wheel_suspension_height,
            weight: definition.drive.force_emitter_max_force,
            rotation: component.rotation,
            mirror: component.mirror,
            voxel: component.position,
            com: [0.0; 3],
        }
    }

    /// -1 for a mirrored axis of the definition (bit 0 x, 1 y, 2 z).
    pub fn sign(&self, axis: usize) -> f32 {
        if self.mirror & (1 << axis) != 0 {
            -1.0
        } else {
            1.0
        }
    }

    /// The rotation as `sub_1400CD940` makes it: nine floats, row by row.
    pub fn turn(&self) -> [f32; 9] {
        self.rotation.map(|v| v as f32)
    }

    /// A direction of the definition in the body (`v * R`, in the
    /// original's order of sums).
    fn turned(&self, v: [f32; 3]) -> [f32; 3] {
        let r = self.turn();
        [(v[1] * r[3] + v[0] * r[0]) + v[2] * r[6], (v[0] * r[1] + v[1] * r[4]) + v[2] * r[7], (v[0] * r[2] + v[1] * r[5]) + v[2] * r[8]]
    }

    /// The component's origin from its body's centre of mass, in metres
    /// (`0.25 * vp - com`, `sub_1401AEA40`).
    pub fn from_com(&self) -> [f32; 3] {
        [0, 1, 2].map(|i| self.voxel[i] as f32 * VOXEL - self.com[i])
    }
}

/// What a wheel keeps, by the original's fields.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct State {
    /// `rotation_speed` (`+680`), turns a second.
    pub rps: f32,
    /// The wheel's angle (`+904`), radians.
    pub angle: f32,
    /// "Wheel Release" as it was (`+908`).
    pub released: bool,
    /// The brake's anchor (`+880`), in the world.
    pub anchor: [f64; 3],
    /// What an owner gathered this tick (`+868`, `+872`).
    pub gathered: [f32; 2],
    /// "Wheel Slip" (`+544`).
    pub slip: bool,
    /// The rail it is on: from and to node (`+328`, `+336`).
    pub link: Option<(u32, u32)>,
    /// The slider's place and axis as last made (`+344`, `+368`).
    pub position: [f64; 3],
    pub axis: [f32; 3],
    /// Whether it has a slider to the rail (`+400`), and how many times
    /// one was made (for whoever keeps the world's joint).
    pub attached: bool,
    pub made: u32,
    /// Ticks before it looks for a rail again (`+944`).
    pub cooldown: u32,
    /// The brake's force of the last tick (`+952`).
    pub brake: [f32; 3],
    /// Step C's command to the slider's motor: force and speed, and
    /// whether the bodies are roused for it (`sub_1400F8150`).
    pub motor: Option<(f32, f32, bool)>,
}

/// A train wheel assembly.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wheel {
    pub params: Params,
    pub state: State,
    pub body: u32,
    pub component: u32,
    /// Its owner (`+856`), and whether it is a bogie itself (`+864`).
    pub owner: u32,
    pub bogie: bool,
    /// Its island (`+936`), [`NONE`] for none.
    pub island: u32,
    /// "Brakes" (number in), "Wheel Slip" (on/off out), "Wheel Release"
    /// (on/off in), its torque slot.
    pub brakes: u32,
    pub slip: u32,
    pub release: u32,
    pub slot: u32,
}

pub const NONE: u32 = u32::MAX;

/// Wheels joined by `train` couplings, and a train piston's drive of them
/// (32 bytes in the original): `+0` how many wheels, `+4` the force of the
/// last tick, `+8` this tick's, `+12` the phase, `+16` the speed, `+24`
/// the first wheel.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Island {
    pub count: i32,
    pub force_before: f32,
    pub force: f32,
    pub phase: f32,
    pub speed: f32,
    pub first: u32,
}

/// What clients are told of a bogie's rail (event 50
/// `set_train_connector_state`, `sub_1401600D0`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Told {
    pub wheel: u32,
    pub position: [f64; 3],
    pub axis: [f32; 3],
    pub attached: bool,
}

/// A bogie's box as the world has it: its middle, its axes (what its x, y
/// and z have become, in the world) and its speed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BogiePose {
    pub origin: [f64; 3],
    pub axes: [[f64; 3]; 3],
    pub velocity: [f32; 3],
}

/// What the rail tick asks of the world.
pub trait RailWorld {
    /// The box of a bogie.
    fn bogie(&self, wheel: usize) -> Option<BogiePose>;
    /// Where a body of the vehicle is.
    fn body(&self, body: u32) -> Option<BodyFrame>;
    /// A bogie's hinge's angle as read after the last step (`J+288`).
    fn hinge_angle(&self, wheel: usize) -> Option<f32>;
}

/// A bogie's box and hinge as `sub_140315CB0` makes them, in the grid of
/// the vehicle (metres from its origin, the body's directions).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bogie {
    pub centre: [f64; 3],
    /// The box's axes: the component's (its rotation's rows).
    pub axes: [[f64; 3]; 3],
    /// The hinge's frame on the body (origin [`Bogie::centre`]) and on the
    /// box (origin its middle), each as the images of its x, y and z; the
    /// hinge turns about z.
    pub hinge_body: [[f64; 3]; 3],
    pub hinge_box: [[f64; 3]; 3],
}

/// The class-36 wheels of a vehicle.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct RailWheels {
    pub wheels: Vec<Wheel>,
    pub islands: Vec<Island>,
}

fn clamp01(x: f32) -> f32 {
    x.max(0.0).min(1.0)
}

impl RailWheels {
    pub fn is_empty(&self) -> bool {
        self.wheels.is_empty()
    }

    /// A wheel as the binder `sub_140315900` takes its nodes: "Brakes"
    /// (`+504`), "Wheel Slip" (`+536`), "Wheel Release" (`+592`), its torque
    /// slot (`+432`).
    pub fn add(&mut self, params: Params, body: u32, component: u32, places: [u32; 3], slot: u32) -> u32 {
        self.wheels.push(Wheel {
            params,
            state: State { axis: [0.0; 3], ..State::default() },
            body,
            component,
            owner: NONE,
            bogie: false,
            island: NONE,
            brakes: places[0],
            slip: places[1],
            release: places[2],
            slot,
        });
        self.wheels.len() as u32 - 1
    }

    /// The bodies' centres of mass from the origin of the grid.
    pub fn set_centres(&mut self, centres: &[[f32; 3]]) {
        for w in &mut self.wheels {
            if let Some(c) = centres.get(w.body as usize) {
                w.params.com = *c;
            }
        }
    }

    /// The loader's pass over each body (`sub_1403C5B40`) **[D]**: the
    /// bogies, the owner, the islands. `body` is the plan of the body
    /// `index`, `kinds` its components' definitions; `steam_part` names the
    /// steam part at a component, whose `+2792` an island it is coupled to
    /// is written into (returned as (steam part, island)).
    pub fn finish_body(
        &mut self,
        index: u32,
        body: &BodyPlan,
        kinds: &[Option<std::sync::Arc<ComponentDefinition>>],
        steam_part: impl Fn(usize) -> Option<u32>,
    ) -> Vec<(u32, u32)> {
        let mine: Vec<usize> = (0..self.wheels.len()).filter(|&i| self.wheels[i].body == index).collect();
        if mine.is_empty() {
            return Vec::new();
        }
        // The furthest along +z and along -z; the first of equals.
        let (mut front, mut back): (Option<usize>, Option<usize>) = (None, None);
        for &i in &mine {
            let z = self.wheels[i].params.voxel[2];
            if front.map_or(true, |f| z > self.wheels[f].params.voxel[2]) {
                front = Some(i);
            }
            if back.map_or(true, |b| z < self.wheels[b].params.voxel[2]) {
                back = Some(i);
            }
        }
        let (Some(front), Some(back)) = (front, back) else { return Vec::new() };
        self.wheels[front].bogie = true;
        self.wheels[back].bogie = true;
        let joined = crate::steam::joined_coupling_pairs(body, kinds);
        let components: Vec<(usize, usize)> = mine.iter().map(|&i| (self.wheels[i].component as usize, i)).collect();
        let wheel_at = |c: usize| components.iter().find(|(component, _)| *component == c).map(|(_, i)| *i);
        let mut steam = Vec::new();
        for &i in &mine {
            self.wheels[i].owner = front as u32;
        }
        for &i in &mine {
            if self.wheels[i].island != NONE {
                continue;
            }
            let island = self.islands.len() as u32;
            self.islands.push(Island { first: i as u32, ..Island::default() });
            // sub_1403C5770, depth first as the original recurses.
            let mut stack = vec![(self.wheels[i].component as usize, 0usize)];
            self.wheels[i].island = island;
            self.islands[island as usize].count += 1;
            while let Some(&mut (c, ref mut k)) = stack.last_mut() {
                let couplings = kinds[c].as_ref().map_or(&[][..], |d| &d.couplings[..]);
                if *k >= couplings.len() {
                    stack.pop();
                    continue;
                }
                let at = *k;
                *k += 1;
                if couplings[at].kind != "train" {
                    continue;
                }
                let Some((other, t)) = joined[c][at] else { continue };
                let theirs = kinds[other].as_ref().map_or(&[][..], |d| &d.couplings[..]);
                let same_name = theirs.get(t).is_some_and(|o| o.name == couplings[at].name);
                if let Some(w) = wheel_at(other) {
                    if same_name && self.wheels[w].island == NONE {
                        self.wheels[w].island = island;
                        self.islands[island as usize].count += 1;
                        stack.push((other, 0));
                    }
                } else if let Some(part) = steam_part(other).filter(|_| same_name) {
                    steam.push((part, island));
                }
            }
        }
        steam
    }

    /// Step A (`sub_140316540`): what an owner gathered is cleared.
    pub fn step_a(&mut self) {
        for w in &mut self.wheels {
            w.state.gathered = [0.0; 2];
            w.state.motor = None;
        }
    }

    /// The sign product of the owner's and the wheel's x axes
    /// (0x140316572..0x14031664B): their rotations' first rows, each
    /// mirrored as its definition's x is.
    fn track_sign(o: &Params, w: &Params) -> f32 {
        let (so, sw) = (if o.mirror & 1 != 0 { -1 } else { 1 }, if w.mirror & 1 != 0 { -1 } else { 1 });
        let (ro, rw) = (&o.rotation, &w.rotation);
        (ro[2] * so * rw[2] * sw + ro[1] * so * rw[1] * sw + rw[0] * so * ro[0] * sw) as f32
    }

    /// Step B of a wheel (`sub_140316550`) **[D]**. `frame` is its body's;
    /// returns the brake's push on the body, at its centre of mass.
    pub fn step_b(&mut self, index: u32, numbers: &[f32], bools: &mut [bool], net: &mut Net, frame: Option<&BodyFrame>) -> Option<Push> {
        let i = index as usize;
        let w = *self.wheels.get(i)?;
        let mut push = None;
        let release = bools.get(w.release as usize).copied().unwrap_or(false);
        if let (Some(o), Some(frame)) = (self.wheels.get(w.owner as usize).copied(), frame) {
            let p = &w.params;
            let v18 = Self::track_sign(&o.params, p);
            let v19 = p.radius * 6.283_185_5;
            let v20 = p.radius + p.radius;
            let brake = numbers.get(w.brakes as usize).copied().unwrap_or(0.0);
            let v21 = (1.0 - brake).max(0.0).min(1.0);
            let com = frame.turn(p.com);
            let vel = frame.velocity_at(com);
            let axis = o.state.axis;
            let v24 = -(((vel[1] * axis[1] + vel[0] * axis[0]) + vel[2] * axis[2]) * v18) / v19;
            let s = &mut self.wheels[i].state;
            s.rps = v24;
            let mut v25 = v24;
            if let Some(slot) = net.slots.get_mut(w.slot as usize).filter(|s| s.joined()) {
                v25 = slot.exchange(p.weight, v24);
                s.rps = v25;
            }
            match self.islands.get(w.island as usize).filter(|island| island.count > 1) {
                Some(island) => {
                    v25 = island.speed;
                    s.rps = v25;
                    let v27 = island.phase - 0.0;
                    let f = (v27 - v27.floor()) + 0.0;
                    s.angle = f * std::f32::consts::PI + f * std::f32::consts::PI;
                }
                None => {
                    let t = ((v25 / 60.0) * v21) * std::f32::consts::PI;
                    s.angle = (t + t) + s.angle;
                }
            }
            let v29 = v25 * 0.995;
            s.rps = v29;
            if o.state.attached {
                let v32 = (v29 - v24).abs();
                let v31 = v29 * v19;
                let mut v33 = clamp01(v32 / 3.0);
                s.slip = v32 > 3.0;
                if v32 > 3.0 {
                    v33 *= 0.25;
                }
                // The point of the component in the world.
                let at = frame.point(frame.turn(p.voxel.map(|v| v as f32 * VOXEL)));
                if v21 >= 0.99 {
                    s.anchor = at;
                } else {
                    let b = f64::from(1.0 - v21);
                    let reach = b * 0.25;
                    let d = [s.anchor[0] - at[0], s.anchor[1] - at[1], s.anchor[2] - at[2]];
                    let q = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
                    let dir = if q <= 0.0 {
                        [0.0; 3]
                    } else {
                        let l = q.sqrt();
                        if l > 0.0 {
                            [d[0] / l, d[1] / l, d[2] / l]
                        } else {
                            [1.0, 0.0, 0.0]
                        }
                    };
                    let v49 = (q * b) as f32;
                    let b32 = b as f32;
                    let mut f = [0.0f32; 3];
                    for k in 0..3 {
                        f[k] = (((dir[k] as f32) * v49) * 6000.0) * v20 - (((vel[k] * b32) * 6000.0) * v20);
                    }
                    s.brake = f;
                    push = Some(Push { force: f, at: frame.point(com), wake: Wake::Never });
                    if q > reach * reach {
                        s.anchor = [0, 1, 2].map(|k| dir[k] * reach + at[k]);
                    }
                }
                let owner = &mut self.wheels[w.owner as usize].state;
                owner.gathered[0] += v33 * v20;
                owner.gathered[1] += ((v33 * v31) * v20) * v18;
            }
        }
        if let Some(out) = bools.get_mut(w.slip as usize) {
            *out = self.wheels[i].state.slip;
        }
        // Wheel Release: taken off the rail as it is pressed.
        let s = &mut self.wheels[i].state;
        if s.released != release && release {
            s.attached = false;
        }
        s.released = release;
        push
    }

    /// Step C of an owner (`sub_1403180B0`) **[D]**: its slider's motor is
    /// given the wheels' mean speed along the rail with a force of
    /// `60000 x` what they gathered, less the brake; nothing gathered, it
    /// is held at no force. `numbers` for the brake.
    pub fn step_c(&mut self, numbers: &[f32]) {
        for w in &mut self.wheels {
            if !w.bogie || !w.state.attached {
                continue;
            }
            let v8 = w.state.gathered[0];
            w.state.motor = Some(if v8 <= 0.001 {
                (0.0, 0.0, false)
            } else {
                let brake = numbers.get(w.brakes as usize).copied().unwrap_or(0.0);
                let v9 = clamp01(1.0 - brake);
                (w.params.sign(0) * ((v8 * 60000.0) * v9), w.state.gathered[1] / v8, true)
            });
        }
    }

    /// The islands turn after the body's step C (`sub_1403AAAE0`,
    /// 0x1403AAD44..0x1403AAE9B) **[D]**: this tick's force becomes the
    /// last; the speed is the body's along the owner's rail, in turns of
    /// the first wheel, plus what the pistons pushed with; the phase goes
    /// on by it. `frames` are the bodies'.
    pub fn settle(&mut self, frames: Option<&[BodyFrame]>) {
        for island in &mut self.islands {
            island.force_before = island.force;
            island.force = 0.0;
            let Some(w) = self.wheels.get(island.first as usize) else { continue };
            let Some(o) = self.wheels.get(w.owner as usize) else { continue };
            let Some(frame) = frames.and_then(|f| f.get(w.body as usize).or(f.first())) else { continue };
            let vel = frame.velocity_at(frame.turn(w.params.com));
            let a = o.state.axis;
            let v39 = -((vel[1] * a[1] + vel[0] * a[0]) + vel[2] * a[2]);
            let pull = (0.050_000_001f32).max(5.0f32.min(v39.abs()) / 5.0) * (island.force_before * 100.0);
            let v40 = pull / ((island.count as f32 * w.params.weight) * 1.4) + v39 / (w.params.radius * 6.283_185_5);
            island.speed = v40;
            island.phase += v40 / 60.0;
            let v43 = island.phase - 0.0;
            island.phase = (v43 - v43.floor()) + 0.0;
        }
    }

    /// The box and hinge of a bogie (`sub_140315CB0`) **[D]**: the box's
    /// middle is `R * (0, r, 0)` (y mirrored as the definition is) from the
    /// component's origin; the hinge's frames turn the component's y to
    /// their z (`Q = rotX(pi/2)` in single precision: on the body `Q * R`,
    /// on the box `Q`).
    pub fn bogie(&self, index: u32) -> Option<Bogie> {
        let w = self.wheels.get(index as usize)?;
        if !w.bogie {
            return None;
        }
        let p = &w.params;
        let hub = p.turned([p.sign(0) * 0.0, p.sign(1) * p.radius, p.sign(2) * 0.0]);
        let centre = [0, 1, 2].map(|i| f64::from(hub[i]) + f64::from(p.voxel[i] as f32 * VOXEL));
        let r = p.turn();
        let rows = [[r[0], r[1], r[2]], [r[3], r[4], r[5]], [r[6], r[7], r[8]]];
        let (c, s) = (1.570_796_4f32.cos(), 1.570_796_4f32.sin());
        let q = [[1.0f32, 0.0, 0.0], [0.0, c, s], [0.0, -s, c]];
        // Q * R, in sub_1400CA430's order of sums.
        let qr = q.map(|row| [0, 1, 2].map(|k| (row[1] * rows[1][k] + row[0] * rows[0][k]) + row[2] * rows[2][k]));
        let f = |m: [[f32; 3]; 3]| m.map(|row| row.map(f64::from));
        Some(Bogie { centre, axes: f(rows), hinge_body: f(qr), hinge_box: f(q) })
    }

    /// A slider's frames for a bogie on a rail at `position` along `axis`
    /// (`sub_1403D90A0`) **[D]**: on the box at `(0, r_s, 0)` (the
    /// suspension height, y mirrored as the definition is), turned half a
    /// turn about x; on the world at the node, x along the rail, z the
    /// rail's side `axis x (0, +-1, 0)` (made of length one), y = z x x.
    /// Returns (origin on the box, axes on the box, origin in the world,
    /// axes in the world); the slider slides along x.
    pub fn slider(&self, index: u32, position: [f64; 3], axis: [f32; 3]) -> Option<([f64; 3], [[f64; 3]; 3], [f64; 3], [[f64; 3]; 3])> {
        let w = self.wheels.get(index as usize)?;
        let sy = w.params.sign(1);
        let mut n = [axis[1] * 0.0 - sy * axis[2], axis[2] * 0.0 - axis[0] * 0.0, sy * axis[0] - axis[1] * 0.0];
        let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        if l > 0.0 {
            n = n.map(|v| v / l);
        }
        let u = [n[1] * axis[2] - n[2] * axis[1], n[2] * axis[0] - n[0] * axis[2], n[0] * axis[1] - n[1] * axis[0]];
        let (cos, sin) = ((std::f32::consts::PI as f64).cos(), (std::f32::consts::PI as f64).sin());
        let on_box = [[1.0, 0.0, 0.0], [0.0, cos, sin], [0.0, -sin, cos]];
        let world = [axis, u, n].map(|v| v.map(f64::from));
        Some(([0.0, f64::from(sy * w.params.suspension), 0.0], on_box, position, world))
    }

    /// Puts a wheel on a rail or takes it off (`sub_1403D90A0`, host): the
    /// slider it had goes; with `attached` a new one is made and its place
    /// and axis kept (`+344`, `+368`).
    fn attach(&mut self, index: usize, position: [f64; 3], axis: [f32; 3], attached: bool, told: &mut Vec<Told>) {
        let s = &mut self.wheels[index].state;
        s.attached = attached;
        if attached {
            s.made = s.made.wrapping_add(1);
            s.position = position;
            s.axis = axis;
            told.push(Told { wheel: index as u32, position, axis, attached: true });
        } else {
            told.push(Told { wheel: index as u32, position: [0.0; 3], axis: [0.0, 0.0, 1.0], attached: false });
        }
    }

    /// The world's tick of a vehicle's wheels on the rails
    /// (`sub_1403D7990`, host) **[D]**. Returns what clients are told.
    pub fn rail_tick(&mut self, rails: &Rails, world: &impl RailWorld, vehicle_damage: bool) -> Vec<Told> {
        let mut told = Vec::new();
        for i in 0..self.wheels.len() {
            if !self.wheels[i].state.attached {
                if self.wheels[i].state.cooldown != 0 {
                    self.wheels[i].state.cooldown -= 1;
                    continue;
                }
                if self.wheels[i].state.released {
                    continue;
                }
                self.find_rail(i, rails, world, &mut told);
                // The brake's anchor where the component is.
                let w = &self.wheels[i];
                if let Some(frame) = world.body(w.body) {
                    let at = frame.point(frame.turn(w.params.voxel.map(|v| v as f32 * VOXEL)));
                    self.wheels[i].state.anchor = at;
                }
                continue;
            }
            self.follow_rail(i, rails, world, &mut told);
            // A bogie on a curve too fast for it comes off (looked at
            // whether or not the dead end above took it off: 0x1403D8738).
            let w = self.wheels[i];
            let (Some(angle), true) = (world.hinge_angle(i), vehicle_damage) else { continue };
            let Some(o) = self.wheels.get(w.owner as usize) else { continue };
            let Some(v) = world.bogie(w.owner as usize).map(|b| b.velocity) else { continue };
            let a = o.state.axis;
            let along = (v[1] * a[1] + v[0] * a[0]) + v[2] * a[2];
            let share = clamp01(20.0 / along.abs());
            if angle.abs() > share * 0.471_238_94 {
                self.wheels[i].state.cooldown = DERAIL_WAIT;
                self.attach(i, [0.0; 3], [0.0, 0.0, 1.0], false, &mut told);
            }
        }
        told
    }

    /// A bogie not on a rail that stands upright looks for one under it
    /// (0x1403D7AA6..0x1403D7F60).
    fn find_rail(&mut self, i: usize, rails: &Rails, world: &impl RailWorld, told: &mut Vec<Told>) {
        let w = self.wheels[i];
        if !w.bogie {
            return;
        }
        let Some(b) = world.bogie(i) else { return };
        // The world's image of the box's -y.
        let y = b.axes[1];
        let (v15, mut v14, v13) = (-y[0] as f32, -y[1] as f32, -y[2] as f32);
        if w.params.mirror & 2 != 0 {
            v14 *= -1.0;
        }
        if !((v15 * 0.0 + v14) + v13 * 0.0 > 0.800_000_01) {
            return;
        }
        let h = -w.params.suspension;
        let p = [f64::from(v15 * h) + b.origin[0], f64::from(v14 * h) + b.origin[1], f64::from(v13 * h) + b.origin[2]];
        let Some(frame) = world.body(w.body) else { return };
        let r = w.params.turn();
        let x = frame.turn([r[0], r[1], r[2]]);
        let reach = f64::from(w.params.radius.max(0.5));
        let hits: Vec<_> = rails.segments_at(p).copied().collect();
        for s in hits {
            let (Some(a), Some(bn)) = (rails.nodes.get(s.from as usize), rails.nodes.get(s.to as usize)) else { continue };
            let (a, bn) = (a.position, bn.position);
            let l = f64::from(s.length);
            let (v31, v30, dz) = (bn[0] - a[0], bn[1] - a[1], bn[2] - a[2]);
            let v32 = ((p[0] - a[0]) * (v31 / l) + v30 / l * (p[1] - a[1]) + dz / l * (p[2] - a[2])) as f32;
            let mut t = v32 / s.length;
            t = if t > 0.0 { t.min(1.0) } else { 0.0 };
            let t64 = f64::from(t);
            let (v34, v35) = (a[2] + t64 * dz, a[1] + t64 * v30);
            let ex = p[0] - (t64 * v31 + a[0]);
            if !(t > 0.0 && t < 1.0 && ex * ex + 0.0 + (p[2] - v34) * (p[2] - v34) < 0.25) {
                continue;
            }
            if !(p[1] > v35 - reach && reach + v35 > p[1]) {
                continue;
            }
            if (x[0] * s.dir[0] + x[1] * s.dir[1]) + x[2] * s.dir[2] > 0.990_000_01 {
                self.wheels[i].state.link = Some((s.from, s.to));
                self.attach(i, a, s.dir, true, told);
            }
        }
    }

    /// A bogie on a rail that has rolled past either end of its segment
    /// goes on to the next, or comes off at a dead end
    /// (0x1403D7F9E..0x1403D86F0).
    fn follow_rail(&mut self, i: usize, rails: &Rails, world: &impl RailWorld, told: &mut Vec<Told>) {
        let Some((from, to)) = self.wheels[i].state.link else { return };
        let (Some(k_from), Some(k_to)) = (rails.link_index(from, to), rails.link_index(to, from)) else { return };
        let Some(b) = world.bogie(i) else { return };
        let link = rails.nodes[from as usize].links[k_from];
        let pf = rails.nodes[from as usize].position;
        let d = link.dir;
        let t = (((b.origin[0] - pf[0]) as f32 * d[0]) + ((b.origin[1] - pf[1]) as f32 * d[1])) + (b.origin[2] - pf[2]) as f32 * d[2];
        if t >= -PAST && t <= link.length + PAST {
            return;
        }
        let forward = t >= -PAST;
        // The node it went past, the links of it that go on, and the one
        // it came by.
        let (node, back) = if forward { (to, k_to) } else { (from, k_from) };
        let links = &rails.nodes[node as usize].links;
        let goes_on: Vec<usize> = (0..links.len())
            .filter(|&k| k != back)
            .filter(|&k| {
                let c = links[k].dir;
                let dot = (d[1] * c[1] + d[0] * c[0]) + d[2] * c[2];
                if forward { dot > 0.5 } else { dot < -0.5 }
            })
            .collect();
        if goes_on.is_empty() {
            self.attach(i, [0.0; 3], [0.0, 0.0, 1.0], false, told);
            return;
        }
        // Of two ways the switch picks: off, the one more to the side
        // `dir x (0, 1, 0)` is against; on, the other.
        let mut pick = goes_on[0];
        if goes_on.len() >= 2 {
            let m = |k: usize| {
                let c = links[k].dir;
                if forward {
                    ((d[1] * 0.0 - d[2]) * c[0] + (d[2] * 0.0 - d[0] * 0.0) * c[1]) + (d[0] - d[1] * 0.0) * c[2]
                } else {
                    (0.0 * -c[1] - (0.0 - d[2]) * c[0]) + (d[0] - 0.0) * -c[2]
                }
            };
            let (c0, c1) = (goes_on[0], goes_on[1]);
            let (high, low) = if m(c0) <= m(c1) { (c1, c0) } else { (c0, c1) };
            pick = if rails.nodes[node as usize].switch { high } else { low };
        }
        let next = links[pick].to;
        let (new_from, new_to, k) = if forward {
            (to, next, pick)
        } else {
            // Turned round: from the far node back to the one passed; the
            // link is the last of it that leads there, or the index as it
            // was where there is none.
            let k = rails.link_index(next, from).unwrap_or(pick);
            (next, from, k)
        };
        let n = &rails.nodes[new_from as usize];
        let Some(l) = n.links.get(k % n.links.len().max(1)) else { return };
        self.wheels[i].state.link = Some((new_from, new_to));
        self.attach(i, n.position, l.dir, true, told);
    }

    /// Writes a wheel's state (`sub_140315A00`, flag 4) after what the
    /// misc parts write: its torque slot (4 bytes on, `input_torque`) and
    /// `rotation_speed` last.
    pub fn write_state(&self, index: u32, state: &mut [u8], net: &Net) {
        let Some(w) = self.wheels.get(index as usize) else { return };
        if state.len() != STATE_LEN {
            return;
        }
        if let Some(slot) = net.slots.get(w.slot as usize) {
            crate::drive::train::write_slot(state, TORQUE_AT, slot);
        }
        state[ROTATION_SPEED_AT..ROTATION_SPEED_AT + 4].copy_from_slice(&w.state.rps.to_le_bytes());
    }

    /// The other way about.
    pub fn read_state(&mut self, index: u32, state: &[u8], net: &mut Net) {
        let Some(w) = self.wheels.get_mut(index as usize).filter(|_| state.len() == STATE_LEN) else { return };
        crate::drive::train::read_slot(state, TORQUE_AT, net.slots.get_mut(w.slot as usize));
        w.state.rps = crate::state::f32_at(state, ROTATION_SPEED_AT);
    }
}

/// Where class 36 has its torque slot and `rotation_speed`, and how long
/// its state is (`classes.in`: `input_torque` raw24 at 4, ..., `electric`
/// raw16, `rotation_speed` f32; checked against `state::Layout` by test).
pub const TORQUE_AT: usize = 4;
pub const ROTATION_SPEED_AT: usize = 62;
pub const STATE_LEN: usize = 66;

#[cfg(test)]
mod tests;
