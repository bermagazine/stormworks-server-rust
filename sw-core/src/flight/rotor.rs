//! Rotors, aircraft propellers and fans: the force emitters (class 2)
//! that work on air.
//!
//! They are the propeller of [`crate::drive::propeller`] over again
//! (`flight.md`, 4; step C is the same `sub_140252E50`): a speed of its
//! own, exchanged with the torque island, of which each tick a part is
//! lost to the load - and what is lost is the thrust. What the air makes
//! of it:
//!
//! * the load is a tenth of the water's, and the force is there only
//!   while the part's origin is above the water;
//! * the force thins with the air at the body's centre of mass - the load
//!   on the island does not;
//! * a part with blades of its own weighs by how many it has: an eighth
//!   of `force_emitter_max_force / 1000` for each;
//! * a rotor's blades are pitched by its "Collective" input, and its two
//!   cyclic inputs move the place the force acts at by 4 m for each unit
//!   and tilt the force by 0.4 for each: that is all of a helicopter's
//!   steering;
//! * **nothing twists the vehicle against a rotor's turning**, except for
//!   the coaxial rotors, which push with two opposite forces a metre
//!   either side of their hub.
//!
//! There is no ground effect or stall. The original's blade mask and
//! five-repair restoration are kept in [`BladeState`]. The separate body
//! is described by [`RotorBlades`]; rebuilding that body after a mask
//! change is still the physics caller's responsibility.
//!
//! The vehicle's logic is to use this for every force emitter that is no
//! water propeller, and [`crate::drive::propeller`] for those.

use std::f32::consts::{PI, TAU};

use crate::drive::attributes::{Attributes, FLAG_PITCH_INPUT, FLAG_WATER_PROPELLER};
use crate::drive::propeller::{reversed, THRUST_DIRECTION};
use crate::drive::torque::Slot;
use crate::drive::{add, dot, limited, scale, sub, BodyFrame, Mount, Push, V3};
use crate::flight::attributes::{Attributes as Flight, FLAG_NO_ROTOR_BODY, FLAG_REACTION_COUPLE};
use crate::space::Wake;

/// Whether the blade mesh (`mesh_1_name`) of a definition counts as loaded
/// on the dedicated server (`flight.md`, 4.2 and 10.2): then a propeller or
/// rotor with blades has the inertia `max_force * blades / 8000` - 35 for
/// an `aircraft_propeller` of four - and if not, `max_force / 1000`: twice
/// that at four blades, and half the thrust. Settled by the original's
/// state blocks of `air_plane` (`truth-air3`, `groundtruth_air_states`):
/// in flight its island turns 19.58 and its propeller keeps 19.34 turns a
/// second after its load, which step C gives with 35 (19.34 to 19.36 at 40
/// to 55 m/s) and not with 70 (19.50 or more at any forward speed); see the
/// test `the_originals_plane_settles_the_blades_inertia`.
pub const BLADE_MESH_LOADED: bool = true;

/// UNVERIFIED in the game (`flight.md`, 4.3 and 10.1): which way the
/// "Roll" input moves and tilts a rotor's force. As read, when 1: a
/// positive input moves the place the force acts at toward the rotor's
/// -x and tilts the force toward its +x, so that the vehicle's +x side
/// goes down.
pub const CYCLIC_ROLL: f32 = 1.0;
/// UNVERIFIED likewise for "Pitch": as read, a positive input moves the
/// place toward the rotor's -z and tilts the force toward +z: the nose
/// (+z) goes down.
pub const CYCLIC_PITCH: f32 = 1.0;
/// The sense of a coaxial rotor's couple (`flight.md`, 4.4 and 10.1). As
/// read, when 1: against the rotor's +y for a rotor that turns and is
/// pitched forward. Checked against the original's `air_coaxial`, which
/// yaws about -y as ours does (`read_aero.md` 4.9, `groundtruth_air_yaw`);
/// its size there is about 1.25 times the original's, not settled.
pub const COUPLE_DIRECTION: f32 = 1.0;

/// What is left of the speed before the load is worked out (0x1409AD79C).
const KEEP: f32 = 0.9999;
/// Where along a blade its speed is taken (0x1409AD6A4).
const BLADE_POINT: f32 = 0.75;
/// The share of the blades' work that loads the shaft (0x1409AD534).
const LOAD: f32 = 0.32;
/// Water loads any emitter this many times as much as air.
const WATER: f32 = 10.0;
/// Newtons for each turn a second lost, per unit of inertia (0x1409AE060).
const THRUST: f32 = 1500.0;
/// The most a rotor accelerates its vehicle, in m/s2; each force of a
/// coaxial rotor's couple likewise.
const THRUST_MOST: f32 = 100.0;
/// Metres the force's place moves for each unit of cyclic input
/// (0x1409ADCE0): the same for every size of rotor.
const CYCLIC_SHIFT: f32 = 4.0;
/// How far the force tilts for each unit of cyclic input (0x1409AD57C);
/// it is not made one long again, so it grows a little too.
const CYCLIC_TILT: f32 = 0.4;
/// Newtons of each force of a coaxial rotor's couple, per unit of load
/// (0x1409AE04C).
const COUPLE: f32 = 800.0;

/// Runtime state of class 2's `active_rotors` (+772),
/// `rotor_repair_ticks` (+840), and pending blade-body rebuild (+836).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BladeState {
    pub active_rotors: u32,
    pub repair_ticks: u32,
    /// The original sets +836 after a blade is lost or restored. The server
    /// consumes it after the next class-2 logic step to rebuild the body.
    pub rebuild: bool,
}

impl Default for BladeState {
    fn default() -> BladeState {
        BladeState { active_rotors: u32::MAX, repair_ticks: 0, rebuild: false }
    }
}

impl BladeState {
    fn mask(count: u32) -> u32 {
        match count {
            0 => 0,
            1..=31 => (1u32 << count) - 1,
            _ => u32::MAX,
        }
    }

    /// The number of active blades among the component's `blade_count`.
    pub fn active_count(&self, count: u32) -> u32 {
        (self.active_rotors & Self::mask(count)).count_ones()
    }

    /// Clears an active blade and sets the original's body-rebuild flag.
    pub fn strike(&mut self, blade: u32) -> bool {
        let Some(bit) = 1u32.checked_shl(blade) else { return false };
        if self.active_rotors & bit == 0 {
            return false;
        }
        self.active_rotors &= !bit;
        self.rebuild = true;
        true
    }

    /// One eligible repair (`sub_1403B14C0`): restore the first missing bit
    /// after five such repairs. No missing blade means no counter increment.
    pub fn repair(&mut self, count: u32) -> bool {
        let count = count.min(32);
        let Some(blade) = (0..count).find(|&i| self.active_rotors & (1u32 << i) == 0) else { return false };
        self.repair_ticks = self.repair_ticks.wrapping_add(1);
        if self.repair_ticks < 5 {
            return false;
        }
        self.repair_ticks = 0;
        self.active_rotors |= 1u32 << blade;
        self.rebuild = true;
        true
    }
}

/// A rotor, propeller or fan as built.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RotorParams {
    /// The component's origin - the hub - from the body's centre of mass,
    /// in the body's frame.
    pub position: V3,
    /// Which way it pushes, in the body's frame: `force_dir` as the
    /// component is turned.
    pub direction: V3,
    /// 1, or -1 where the push is turned round: the cyclic's tilt of the
    /// force is turned round with it, its shift of the force's place not.
    pub sense: f32,
    /// Which way "Roll" and "Pitch" tilt the force, in the body's frame:
    /// the component's x and z, mirrored with it.
    pub roll: V3,
    pub pitch: V3,
    /// The component's x and z as they are, in the body's frame: a
    /// coaxial rotor's couple pushes along the first, a metre along the
    /// second either side of the hub.
    pub across: V3,
    pub along: V3,
    /// Its weight in its torque island (`sub_140251E90`).
    pub inertia: f32,
    /// Whether that weight is proportional to active blade count
    /// (`sub_140251E90`).
    pub blade_count_scales_inertia: bool,
    /// Metres the blades' working point goes for each turn.
    pub advance: f32,
    pub blade_efficiency: f32,
    pub efficiency: f32,
    /// How many blades (`blade_count` of the component; 4 when left out).
    pub blades: f32,
    /// `force_emitter_rotation_speed`: how fast it is shown turning.
    pub rotation_speed: f32,
    /// Its number inputs are "Roll", "Pitch" and "Collective" - or, for a
    /// fan, which goes the same way through the code, none at all. One
    /// that is not takes the blades' pitch alone (aircraft propeller,
    /// tail rotor).
    pub cyclic: bool,
    /// A coaxial rotor: it twists its vehicle.
    pub couple: bool,
    /// Which way that twist goes for this placement: -1 for one that is
    /// mirrored an odd number of times.
    pub couple_sign: f32,
}

impl RotorParams {
    /// `flags`, `drive` and `flight` are the definition's, `blade_count`
    /// what the vehicle states for the component (4 when it states none),
    /// `mount` where the vehicle has it.
    pub fn new(flags: u64, drive: &Attributes, flight: &Flight, blade_count: u32, mount: &Mount) -> RotorParams {
        debug_assert!(flags & FLAG_WATER_PROPELLER == 0, "a water propeller is drive::propeller's");
        let blades = blade_count as f32;
        let blade_count_scales_inertia = flight.blade_mesh && BLADE_MESH_LOADED;
        let share = if blade_count_scales_inertia { blades / 8.0 } else { 1.0 };
        let sign = THRUST_DIRECTION * if reversed(mount, drive.force_dir) { -1.0 } else { 1.0 };
        let signs = mount.signs();
        // The push is along the mirrored copy's `force_dir` (def+2080..2088
        // times the mirror signs in `sub_1402380A0`; step C `sub_140252E50`
        // reads it from that copy, `comp+88`), turned by `R`: a rotor mirrored
        // in y - the far half of a coaxial pair turned round, as players
        // build them - pushes along its -y, the same way as its unmirrored
        // twin. `s1` (`reversed`) asks only whether the x or z part is
        // there, so a push along x or z mirrored on its own axis comes out
        // as it was.
        let pushed = mount.mirror(drive.force_dir);
        let (across, along) = (mount.turn([1.0, 0.0, 0.0]), mount.turn([0.0, 0.0, 1.0]));
        // The hinge of the blades' body is what the sign is asked of: no
        // such body, no sign.
        let odd = flags & FLAG_NO_ROTOR_BODY == 0 && signs[0] * signs[1] * signs[2] < 0.0;
        RotorParams {
            position: mount.position,
            direction: scale(mount.turn(pushed), sign),
            sense: sign,
            roll: scale(across, signs[0] * CYCLIC_ROLL),
            pitch: scale(along, signs[2] * CYCLIC_PITCH),
            across,
            along,
            inertia: drive.force_emitter_max_force * share / 1000.0,
            blade_count_scales_inertia,
            advance: 2.0 * PI * BLADE_POINT * drive.force_emitter_rotation_speed * drive.force_emitter_blade_physics_length,
            blade_efficiency: drive.force_emitter_blade_efficiency,
            efficiency: drive.force_emitter_efficiency,
            blades,
            rotation_speed: drive.force_emitter_rotation_speed,
            cyclic: flags & FLAG_PITCH_INPUT == 0,
            couple: flags & FLAG_REACTION_COUPLE != 0,
            couple_sign: COUPLE_DIRECTION * if odd { -1.0 } else { 1.0 },
        }
    }
}

/// A rotor as it is.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct RotorState {
    /// `prop_vel`: its own speed, in turns a second.
    pub prop_vel: f32,
    /// `render_rotation_vel`: the speed it is shown turning at.
    pub render_rotation_vel: f32,
    /// `prop_rot`: how far it is shown turned, in radians.
    pub prop_rot: f32,
    /// How fast the air comes at the blades from the vehicle's own motion
    /// and the wind, in m/s (`comp+620`).
    pub inflow: f32,
    /// `blade_pitch`: a whole number the vehicle states, or the
    /// definition's `force_emitter_default_pitch` - 1 for all but the
    /// tail rotor, so that an input can only take pitch off.
    pub blade_pitch: f32,
    /// `collective`: what the input adds, -1 to 1.
    pub collective: f32,
    /// `input_value`: the cyclic inputs "Roll" and "Pitch", -1 to 1.
    pub cyclic: [f32; 2],
    /// `folded`: it turns at half its island's speed and pushes nothing.
    pub folded: bool,
}

impl RotorState {
    pub fn new(blade_pitch: f32) -> RotorState {
        RotorState { blade_pitch, ..RotorState::default() }
    }

    /// The pitch of the blades, -1 to 1.
    pub fn pitch(&self) -> f32 {
        (self.blade_pitch + self.collective).clamp(-1.0, 1.0)
    }
}

/// What a rotor pushes with in a tick: its thrust, and for a coaxial
/// rotor the two forces of its couple.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Forces {
    pushes: [Push; 3],
    count: usize,
    /// The load of the blades (`q`): what a coaxial rotor's couple goes
    /// by.
    pub load: f32,
}

impl Forces {
    fn none(load: f32) -> Forces {
        Forces { pushes: [Push { force: [0.0; 3], at: [0.0; 3], wake: Wake::Never }; 3], count: 0, load }
    }

    fn add(&mut self, push: Push) {
        self.pushes[self.count] = push;
        self.count += 1;
    }

    /// The thrust first, then the couple.
    pub fn as_slice(&self) -> &[Push] {
        &self.pushes[..self.count]
    }

    pub fn thrust(&self) -> Option<&Push> {
        self.as_slice().first()
    }
}

/// Where a rotor's hub is, in the world: the place to ask the water's
/// height for.
pub fn place(p: &RotorParams, body: &BodyFrame) -> [f64; 3] {
    body.point(body.turn(p.position))
}

/// Step B (`sub_140252240`): how fast the air meets the blades because
/// the vehicle moves and the wind blows. It goes by the pitch the last
/// tick left, along `R force_dir` as the part is turned - without the
/// mirror flag `s1` (`comp+1880`), which only the force and the motor take
/// (`read_aero.md` 4.1, line 5).
pub fn inflow(p: &RotorParams, state: &mut RotorState, body: &BodyFrame, wind: V3) {
    if state.folded {
        return;
    }
    let sign = if state.blade_pitch + state.collective >= 0.0 { 1.0 } else { -1.0 };
    let moving = body.velocity_at(body.turn(p.position));
    state.inflow = sign * dot(body.turn(scale(p.direction, p.sense)), sub(wind, moving));
}

/// Step C (`sub_140252E50`): the rotor meets its island, loses speed to
/// its load, and pushes. `inputs` are its number inputs in the order the
/// definition has them - "Roll", "Pitch", "Collective" for a rotor, the
/// one of a propeller or tail rotor first, none for a fan; `height` is
/// how far its hub ([`place`]) is above the water; `inside` whether it
/// sits in a closed compartment of the hull, where it pushes nothing.
pub fn tick(p: &RotorParams, state: &mut RotorState, inputs: [f32; 3], body: &BodyFrame, height: f32, inside: bool, slot: &mut Slot) -> Forces {
    if state.folded {
        if slot.joined() {
            state.prop_vel = slot.exchange(p.inertia, state.prop_vel) * 0.5;
        }
        return Forces::none(0.0);
    }
    // No rate and no smoothing: the inputs of this tick, bounded as the
    // original bounds them (an input that is no number is -1 there).
    let bound = |v: f32| crate::drive::bounded(v, -1.0, 1.0);
    let collective = if p.cyclic {
        state.cyclic = [bound(inputs[0]), bound(inputs[1])];
        inputs[2]
    } else {
        inputs[0]
    };
    state.collective = bound(collective);

    if slot.joined() {
        // What goes to the island is the speed the last tick's load left.
        state.render_rotation_vel = state.prop_vel;
        state.prop_vel = slot.exchange(p.inertia, state.prop_vel);
    }
    let speed = state.prop_vel * KEEP;
    let pitch = state.pitch();
    let work = (p.advance * speed * pitch + pitch * state.inflow) * p.blade_efficiency * p.blades * LOAD;
    let mut load = if p.inertia > 0.0 { (0.5 * work / p.inertia).clamp(-10.0, 10.0) } else { 0.0 };
    if height < 0.0 {
        load *= WATER;
    }
    let lost = speed * load * load / (1.0 + load * load);
    state.prop_vel = speed - lost;
    let thrust = lost * p.inertia * THRUST * p.efficiency * if pitch >= 0.0 { 1.0 } else { -1.0 };
    state.prop_rot = (state.prop_rot + 0.5 * state.render_rotation_vel * p.rotation_speed / 60.0) % TAU;

    let mut forces = Forces::none(work);
    // Only above the water, and not from inside a hull.
    if height < 0.0 || inside {
        return forces;
    }
    let thick = crate::flight::air::air(body.mass_height());
    let [roll, pitching] = state.cyclic;
    let tilt = add(scale(p.roll, roll), scale(p.pitch, pitching));
    let at = body.turn(sub(p.position, scale(tilt, CYCLIC_SHIFT)));
    let force = scale(body.turn(add(p.direction, scale(tilt, CYCLIC_TILT * p.sense))), thrust * thick);
    forces.add(Push { force: limited(force, THRUST_MOST, body.mass), at: body.point(at), wake: Wake::OnChange });
    if p.couple {
        let grip = (state.blade_pitch + state.collective + 0.1).abs().clamp(0.0, 1.0);
        let twist = scale(body.turn(p.across), grip * work * p.couple_sign * COUPLE * thick);
        let lever = body.turn(p.along);
        let hub = body.turn(p.position);
        forces.add(Push { force: limited(scale(twist, -1.0), THRUST_MOST, body.mass), at: body.point(add(hub, lever)), wake: Wake::Never });
        forces.add(Push { force: limited(twist, THRUST_MOST, body.mass), at: body.point(sub(hub, lever)), wake: Wake::Never });
    }
    forces
}

/// A rotor's blades as a body of their own (`sub_14024FE90` ->
/// `sub_1402505D0`, every class-2 part without [`FLAG_NO_ROTOR_BODY`] that
/// has a blade, water propellers included; `read_aero.md` 4.5, 4.6): a
/// compound of one box per blade on a hinge about the rotor's axis, which
/// collides with the world and with other vehicles - a spinning rotor that
/// meets a wall or the ground throws its vehicle about. It weighs 100 N
/// whatever the vehicle (an extra mass of 10 kg of the mass-ratio rule,
/// `crate::joint::mass_ratio`), has no damping, and the inertia Bullet
/// gives a compound: that of the box around its children
/// ([`RotorBlades::inertia`]). It is told to no client (no element in event
/// 129).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RotorBlades {
    /// The hub - the component's origin - in the body's grid, metres.
    pub hub: V3,
    /// The component's own x, y and z as it is turned, in the body's
    /// frame: the frame of the blades' body, which no mirror changes. The
    /// hinge goes about y.
    pub x: V3,
    pub axis: V3,
    pub z: V3,
    /// Each blade's length `L = (blade_length 0.4 + 0.8) Lb`, how far up
    /// the axis they are (`force_emitter_blade_height`, down it for a part
    /// mirrored in y), how many.
    pub length: f32,
    pub height: f32,
    pub count: u32,
    /// What is added to every blade's angle: half a turn for a part
    /// mirrored in x (new in v1.15.33, `sub_1402A4A30`: `def+64 & 1`); a
    /// mirror in z does nothing.
    pub start: f32,
    /// `s1 * m * sy` of the motor's target (`read_aero.md` 4.2, line 14):
    /// `s1` is -1 when `comp+1880` is set - the mirror flag of the axis a
    /// push along x or z points along (`sub_140251D30`), so +1 for every
    /// push along y - `m` -1 when the mount's flips multiply to -1, and
    /// `sy` -1 for a part mirrored in y.
    pub sign: f32,
    /// `force_emitter_rotation_speed` (`def+2100`).
    pub rotation_speed: f32,
}

/// A blade's box is `L / 2` along the blade, this thick along the axis
/// and this wide (half sizes, `0x3D800000` and `0x3E800000` at
/// 0x140250CE8 / 0x140250C9B), its middle `L / 2 + BLADE_ROOT` out from
/// the hub.
pub const BLADE_HALF_THICKNESS: f32 = 0.0625;
pub const BLADE_HALF_CHORD: f32 = 0.25;
pub const BLADE_ROOT: f32 = 0.25;
/// What the blades' hinge motor may give in one step, N m s: xmm9 at
/// 0x140253317, loaded from `dword_1409AE054` (1000.0) at 0x1402530B0.
pub const BLADE_MOTOR_IMPULSE: f32 = 1000.0;
/// Bullet's collision margin of a box (`CONVEX_DISTANCE_MARGIN`, 0.04): a
/// child box's bounds in its compound are its half sizes less this, turned,
/// plus this (`btTransformAabb`); the compound's own margin is 0. Stock
/// Bullet 2.8x, UNVERIFIED in the original's build (`sub_1400ED3B0` makes
/// the boxes; their margin was not read).
pub const BULLET_BOX_MARGIN: f32 = 0.04;

impl RotorBlades {
    /// The blades of a rotor or propeller as built, `None` for one that has
    /// no such body. `blade_length` is the component's (0.5 when left
    /// out).
    pub fn of(flags: u64, drive: &Attributes, blade_length: f32, count: u32, mount: &Mount) -> Option<RotorBlades> {
        if flags & FLAG_NO_ROTOR_BODY != 0 || count == 0 {
            return None;
        }
        let signs = mount.signs();
        let length = (blade_length * 0.4 + 0.8) * drive.force_emitter_blade_physics_length;
        if !(length > 0.0) {
            return None;
        }
        // `comp+1880` (`sub_140251D30`): the mirror of x for a push with an
        // x part, of z (winning) for one with a z part.
        let mut s1 = 1.0;
        if drive.force_dir[0] != 0.0 {
            s1 = signs[0];
        }
        if drive.force_dir[2] != 0.0 {
            s1 = signs[2];
        }
        let m = if signs[0] * signs[1] * signs[2] < 0.0 { -1.0 } else { 1.0 };
        Some(RotorBlades {
            hub: mount.position,
            x: mount.turn([1.0, 0.0, 0.0]),
            axis: mount.turn([0.0, 1.0, 0.0]),
            z: mount.turn([0.0, 0.0, 1.0]),
            length,
            height: drive.force_emitter_blade_height * signs[1],
            count,
            start: if signs[0] < 0.0 { PI } else { 0.0 },
            sign: s1 * m * signs[1],
            rotation_speed: drive.force_emitter_rotation_speed,
        })
    }

    /// A blade's angle about the axis.
    fn angle(&self, blade: u32) -> f32 {
        TAU / self.count as f32 * blade as f32 + self.start
    }

    /// Each blade's angle about the axis and its middle in the blades' own
    /// frame (its x and z), from the middle: `RotY(a) (-(L/2 + 0.25), 0, 0)`.
    fn laid(&self) -> impl Iterator<Item = (f32, [f32; 2])> + '_ {
        (0..self.count).map(move |i| {
            let a = self.angle(i);
            let r = -(self.length * 0.5 + BLADE_ROOT);
            (a, [r * a.cos(), -r * a.sin()])
        })
    }

    /// Each blade: its middle from the body's middle, and its direction
    /// out from the hub (one every `2 pi / n`, as `sub_1402505D0` lays them).
    pub fn blades(&self) -> impl Iterator<Item = (V3, V3)> + '_ {
        (0..self.count).map(move |i| {
            let a = self.angle(i);
            let out = add(scale(self.x, a.cos()), scale(self.z, -a.sin()));
            (scale(out, -(self.length * 0.5 + BLADE_ROOT)), out)
        })
    }

    /// What the original takes for the middle of the blades that are left
    /// (`comp+824`), from the hub, in the rotor's own frame (its x, axis
    /// and z): the sum of their places over one more than their number -
    /// `sub_1402505D0` starts its count at 1 - so four blades 0.5 m up have
    /// their middle at 0.4 m.
    pub fn active_centroid(&self, active: u32) -> Option<V3> {
        let count = self.count.min(32);
        let radius = -(self.length * 0.5 + BLADE_ROOT);
        let mut sum = [0.0; 3];
        let mut n = 0u32;
        for i in 0..count {
            if active & (1u32 << i) == 0 {
                continue;
            }
            let angle = self.angle(i);
            sum[0] += radius * angle.cos();
            sum[1] += self.height;
            sum[2] += -radius * angle.sin();
            n += 1;
        }
        (n != 0).then(|| scale(sum, 1.0 / (n + 1) as f32))
    }

    /// The active blade struck at a kind-1 contact. `contact` is the point
    /// in the blades' own frame carried in the event's vector normally used
    /// for the contact normal; the original adds the active compound
    /// centroid, then chooses the nearest angular sector (`sub_1403AF550`,
    /// `0x1403AF7F1`; v1.15.33 `sub_1404033B0`). It leaves out the half turn
    /// of a part mirrored in x ([`RotorBlades::start`]): of four such blades
    /// the one across from the one hit is lost.
    pub fn blade_at(&self, active: u32, contact: V3) -> Option<u32> {
        let centre = self.active_centroid(active)?;
        let point = add(contact, centre);
        let length = (point[0] * point[0] + point[1] * point[1] + point[2] * point[2]).sqrt();
        if !length.is_finite() || length < 0.0001 || self.count == 0 {
            return None;
        }
        let x = point[0] / length;
        let z = point[2] / length;
        let angle = z.clamp(-1.0, 1.0).acos();
        let sine = angle.sin();
        let cosine = angle.cos();
        // `sub_1400C83C0` chooses between +/- acos(dot) by which rotated
        // vector is closer to the supplied one.
        let negative = (x - sine).abs() + (z - cosine).abs();
        let positive = (x + sine).abs() + (z - cosine).abs();
        let signed = if negative <= positive { -angle } else { angle };
        let step = TAU / self.count as f32;
        let rounded = ((1.0 / step) * (PI - signed) + 0.5).floor();
        let sector = ((rounded * step) / step + 0.5).floor() - 1.0;
        let sector = if sector < 0.0 { sector + self.count as f32 } else { sector };
        if !sector.is_finite() || sector < 0.0 || sector >= self.count as f32 {
            return None;
        }
        let blade = sector as u32;
        (active & (1u32 << blade) != 0).then_some(blade)
    }

    /// Bullet's inertia of the compound for `mass` (`sub_1400EC950` asks
    /// the shape for `calculateLocalInertia` once every child is in):
    /// `m / 12 (ly2 + lz2, lx2 + lz2, lx2 + ly2)` with `l` the sides of the
    /// box around the children ([`BULLET_BOX_MARGIN`]), about the blades'
    /// own x, axis and z (`read_aero.md` 4.6).
    pub fn inertia(&self, mass: f32) -> V3 {
        let half = [self.length * 0.5, BLADE_HALF_THICKNESS, BLADE_HALF_CHORD];
        let n = self.count.max(1) as f32;
        let inner = half.map(|h| h - BULLET_BOX_MARGIN);
        let mean = self.laid().fold([0.0f32; 2], |sum, (_, c)| [sum[0] + c[0] / n, sum[1] + c[1] / n]);
        let (mut low, mut high) = ([f32::MAX; 3], [f32::MIN; 3]);
        for (a, c) in self.laid() {
            // RotY(a) turns the child's x to (cos a, 0, -sin a) and its z
            // to (sin a, 0, cos a).
            let (cos, sin) = (a.cos().abs(), a.sin().abs());
            let reach = [cos * inner[0] + sin * inner[2], inner[1], sin * inner[0] + cos * inner[2]].map(|r| r + BULLET_BOX_MARGIN);
            let centre = [c[0] - mean[0], 0.0, c[1] - mean[1]];
            for k in 0..3 {
                low[k] = low[k].min(centre[k] - reach[k]);
                high[k] = high[k].max(centre[k] + reach[k]);
            }
        }
        let sq = [0, 1, 2].map(|k| (high[k] - low[k]) * (high[k] - low[k]));
        [mass / 12.0 * (sq[1] + sq[2]), mass / 12.0 * (sq[0] + sq[2]), mass / 12.0 * (sq[0] + sq[1])]
    }


    /// How fast the blades are driven, radians a second, as the original's
    /// step C gives its hinge (`sub_1400F9600` at 0x14025332C): `-(s1 *
    /// comp+340 * rotation_speed * m * sy)` with no factor of 2 pi, where
    /// `comp+340` is the part's speed before this tick's exchange with its
    /// island (`render_rotation_vel`, which keeps its last value off an
    /// island). `sy` is in the hinge's axis; `s1 * m` is
    /// [`RotorBlades::sign`]. The sense for a part unflipped is the one
    /// taken before (UNVERIFIED which way Bullet's hinge Z, `R_comp Rx`,
    /// points along the part's y).
    pub fn speed(&self, render_rotation_vel: f32) -> f32 {
        -self.sign * render_rotation_vel * self.rotation_speed
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::motor::{self, MotorParams, MotorState};
    use crate::drive::torque::Net;
    use crate::drive::{cross, length, Infinite};

    const MOTOR_SMALL: MotorParams = MotorParams { max_force: 2.0, magnitude: 1.2 };
    const MOTOR_MEDIUM: MotorParams = MotorParams { max_force: 60.0, magnitude: 1.1 };
    const MOTOR_LARGE: MotorParams = MotorParams { max_force: 250.0, magnitude: 1.05 };

    /// The game's air emitters (4.6): flags, the attributes, whether they
    /// have blades of their own.
    fn kind(name: &str) -> (u64, Attributes, Flight) {
        let (flags, force, speed, length, blades, efficiency, pitch, mesh) = match name {
            "aircraft_propeller" => (0x5, 70000.0, 3.0, 1.25, 0.02, 1.0, 1.0, true),
            "tail_rotor" => (0x5, 4000.0, 1.0, 1.0, 0.01, 1.0, 0.0, true),
            "large_rotor" => (0x2000_0001, 40000.0, 1.0, 4.0, 0.01, 1.25, 1.0, true),
            "rotor_coaxial_small" => (0x4000_0001, 50000.0, 1.0, 4.0, 0.01, 1.25, 1.0, true),
            "fan_small" => (0x8_0000, 2000.0, 1.0, 1.5, 0.01, 1.0, 1.0, false),
            "fan_large" => (0x8_0000, 10000.0, 1.0, 4.1, 0.01, 1.0, 1.0, false),
            other => panic!("{other}"),
        };
        let drive = Attributes {
            force_emitter_max_force: force,
            force_emitter_rotation_speed: speed,
            force_emitter_blade_physics_length: length,
            force_emitter_blade_efficiency: blades,
            force_emitter_efficiency: efficiency,
            force_emitter_default_pitch: pitch,
            force_dir: [0.0, 1.0, 0.0],
            ..Attributes::default()
        };
        (flags, drive, Flight { blade_mesh: mesh, ..Flight::default() })
    }

    const UPRIGHT: [i32; 9] = [1, 0, 0, 0, 1, 0, 0, 0, 1];

    /// Upright - pushing up - at the body's centre of mass.
    fn rotor(name: &str, blades: u32) -> RotorParams {
        let (flags, drive, flight) = kind(name);
        RotorParams::new(flags, &drive, &flight, blades, &Mount::new([0, 0, 0], UPRIGHT, 0, [0.0; 3]))
    }

    fn body(velocity: V3, y: f64) -> BodyFrame {
        BodyFrame::new([0.0, y, 0.0], [0.0, 0.0, 0.0, 1.0], velocity, [0.0; 3], 100_000.0)
    }

    /// A rotor whose inputs a script has made no number (a sample's
    /// flight controller that ran out of time): the original's bounds make
    /// each -1, so the rotor still pushes - and tilted, full on - where
    /// passing the no-number on left it pushing nothing at all.
    #[test]
    fn a_rotor_given_no_number_takes_it_as_minus_one() {
        let p = rotor("rotor_coaxial_small", 4);
        let mut state = RotorState { prop_vel: 15.0, ..RotorState::new(1.0) };
        let mut slot = Slot::default();
        let forces = tick(&p, &mut state, [f32::NAN; 3], &body([0.0; 3], 10.0), 10.0, false, &mut slot);
        assert_eq!((state.cyclic, state.collective), ([-1.0, -1.0], -1.0));
        assert!(forces.as_slice().iter().all(|f| f.force.iter().all(|v| v.is_finite())));
        // Full pitch less one is flat: it gives way, as the original's would.
        let mut state = RotorState { prop_vel: 15.0, ..RotorState::new(1.0) };
        let forces = tick(&p, &mut state, [f32::NAN, f32::NAN, 0.0], &body([0.0; 3], 10.0), 10.0, false, &mut slot);
        let thrust = forces.thrust().expect("it pushes");
        assert!(thrust.force.iter().all(|v| v.is_finite()) && length(thrust.force) > 100.0, "{thrust:?}");
    }

    #[test]
    fn a_rotor_is_what_the_note_makes_of_it() {
        // flight.md 4.6: inertia and metres a turn.
        for (name, blades, inertia, advance) in [
            ("aircraft_propeller", 4, 35.0, 17.6715),
            ("tail_rotor", 4, 2.0, 4.7124),
            ("tail_rotor", 2, 1.0, 4.7124),
            ("large_rotor", 4, 20.0, 18.8496),
            ("rotor_coaxial_small", 3, 18.75, 18.8496),
            ("fan_small", 4, 2.0, 7.0686),
            ("fan_large", 4, 10.0, 19.3208),
        ] {
            let p = rotor(name, blades);
            let weight = if BLADE_MESH_LOADED || name.starts_with("fan") { inertia } else { inertia * 8.0 / blades as f32 };
            assert!((p.inertia - weight).abs() < 1e-4 && (p.advance - advance).abs() < 1e-3, "{name}: {p:?}");
        }
        let p = rotor("large_rotor", 4);
        assert_eq!((p.direction, p.cyclic, p.couple), ([0.0, THRUST_DIRECTION, 0.0], true, false));
        assert_eq!((p.roll, p.pitch), ([CYCLIC_ROLL, 0.0, 0.0], [0.0, 0.0, CYCLIC_PITCH]));
        // A fan goes the rotors' way through the code; it has no inputs,
        // so all three are nothing and its blades stay as they are.
        assert!(!rotor("aircraft_propeller", 4).cyclic && !rotor("tail_rotor", 2).cyclic && rotor("fan_small", 4).cyclic && rotor("rotor_coaxial_small", 3).couple);
        // Mirrored, the cyclic's axes go with the part; the push along y
        // turns round with a mirror in y (the mirrored definition's
        // `force_dir`, `sub_1402380A0`) and with no other; and the couple
        // of a part mirrored once does.
        let (flags, drive, flight) = kind("rotor_coaxial_small");
        let mirrored = |mirror| RotorParams::new(flags, &drive, &flight, 3, &Mount::new([0, 0, 0], UPRIGHT, mirror, [0.0; 3]));
        assert_eq!((mirrored(1).roll, mirrored(1).pitch, mirrored(1).direction), ([-CYCLIC_ROLL, 0.0, 0.0], [0.0, 0.0, CYCLIC_PITCH], [0.0, THRUST_DIRECTION, 0.0]));
        assert_eq!((mirrored(4).pitch, mirrored(2).direction), ([0.0, 0.0, -CYCLIC_PITCH], [0.0, -THRUST_DIRECTION, 0.0]));
        assert_eq!((mirrored(5).direction, mirrored(7).direction), ([0.0, THRUST_DIRECTION, 0.0], [0.0, -THRUST_DIRECTION, 0.0]));
        assert_eq!([0, 1, 2, 3, 7].map(|m| mirrored(m).couple_sign), [1.0, -1.0, -1.0, 1.0, -1.0].map(|s: f32| s * COUPLE_DIRECTION));
    }

    /// A player's plane (2026-11-22): a
    /// `rotor_coaxial_light` on the nose, its y along the body's +z, and
    /// on its second shaft a `rotor_coaxial_light_end` turned round and
    /// mirrored in y (`r="-1,0,0,0,0,-1,0,-1,0" t="2"`). With the
    /// definition's `force_dir` unmirrored the far rotor pushed astern and
    /// the two cancelled: "with two propellers it does not take off, with
    /// one it flies". In the original both push forward.
    #[test]
    fn a_coaxial_pair_turned_round_and_mirrored_pushes_one_way() {
        // Both definitions are this one's in all that matters here.
        let (flags, drive, flight) = kind("rotor_coaxial_small");
        let p = RotorParams::new(flags, &drive, &flight, 3, &Mount::new([0, 2, 25], [1, 0, 0, 0, 0, 1, 0, -1, 0], 0, [0.0; 3]));
        let q = RotorParams::new(flags, &drive, &flight, 3, &Mount::new([0, 2, 26], [-1, 0, 0, 0, 0, -1, 0, -1, 0], 2, [0.0; 3]));
        assert_eq!((p.direction, q.direction), ([0.0, 0.0, THRUST_DIRECTION], [0.0, 0.0, THRUST_DIRECTION]));
    }

    #[test]
    fn thrust_is_the_speed_a_rotor_loses() {
        // The note's check values (4.6) at 10 turns a second after the
        // exchange, full pitch, standing: load, turns lost, newtons.
        for (name, x, gone, newtons) in [("aircraft_propeller", 0.06462, 0.04158, 2183.0), ("large_rotor", 0.06031, 0.03624, 1359.0), ("tail_rotor", 0.15078, 0.22227, 667.0)] {
            if !BLADE_MESH_LOADED {
                break;
            }
            let p = rotor(name, 4);
            let mut state = RotorState { prop_vel: 10.0, ..RotorState::new(1.0) };
            let mut slot = Slot::default();
            // (No input can add to a pitch of 1: for the tail rotor, whose
            // own is 0, the state is given it.)
            let forces = tick(&p, &mut state, [0.0; 3], &body([0.0; 3], 0.0), 5.0, false, &mut slot);
            let push = forces.thrust().unwrap();
            assert!((forces.load * 0.5 / p.inertia - x).abs() < 2e-5 && (9.999 - state.prop_vel - gone).abs() < 2e-5, "{name}: {forces:?} {state:?}");
            assert!((push.force[1] * THRUST_DIRECTION - newtons).abs() < 1.0 && push.force[0] == 0.0 && push.force[2] == 0.0, "{name}: {push:?}");
            assert_eq!((push.at, push.wake, forces.as_slice().len()), ([0.0; 3], Wake::OnChange, 1));
        }
        let p = rotor("large_rotor", 4);
        let run = |state: &mut RotorState, inputs: [f32; 3], frame: &BodyFrame, height: f32, inside: bool| {
            tick(&p, state, inputs, frame, height, inside, &mut Slot::default()).thrust().map(|push| push.force[1] * THRUST_DIRECTION)
        };
        let fresh = || RotorState { prop_vel: 20.0, ..RotorState::new(1.0) };
        let full = run(&mut fresh(), [0.0; 3], &body([0.0; 3], 0.0), 5.0, false).unwrap();
        // With the pitch the definition gives, 1, the collective can only
        // take pitch off: half of it, a quarter of the thrust; all of it,
        // none; more than all, and it pushes down.
        let half = run(&mut fresh(), [0.0, 0.0, -0.5], &body([0.0; 3], 0.0), 5.0, false).unwrap();
        assert!((half / full - 0.25).abs() < 0.01 && (run(&mut fresh(), [0.0, 0.0, 1.0], &body([0.0; 3], 0.0), 5.0, false).unwrap() - full).abs() < 1e-3, "{half} {full}");
        assert_eq!(run(&mut fresh(), [0.0, 0.0, -1.0], &body([0.0; 3], 0.0), 5.0, false), Some(0.0));
        assert!(run(&mut fresh(), [0.0, 0.0, -2.0], &body([0.0; 3], 0.0), 5.0, false) == Some(0.0));
        // The air is that at the centre of mass (`a5[16]`).
        let hung = BodyFrame { mass_centre: [0.0, -4000.0, 0.0], ..body([0.0; 3], 5000.0) };
        assert_eq!(run(&mut fresh(), [0.0; 3], &hung, 5.0, false), run(&mut fresh(), [0.0; 3], &body([0.0; 3], 1000.0), 5.0, false));
        let mut flat = RotorState { prop_vel: 20.0, ..RotorState::new(0.0) };
        assert!(run(&mut flat, [0.0, 0.0, -0.5], &body([0.0; 3], 0.0), 5.0, false).unwrap() < -0.2 * full);
        // Thinner air, less push, and the same load on the shaft.
        let (mut low, mut high) = (fresh(), fresh());
        let thin = run(&mut high, [0.0; 3], &body([0.0; 3], 5000.0), 5.0, false).unwrap();
        run(&mut low, [0.0; 3], &body([0.0; 3], 0.0), 5.0, false);
        assert!((thin / full - 0.529).abs() < 0.001 && low.prop_vel == high.prop_vel);
        // Under water, or inside a hull, it pushes nothing - and under
        // water it is loaded ten times as much.
        let (mut wet, mut shut) = (fresh(), fresh());
        assert_eq!(run(&mut wet, [0.0; 3], &body([0.0; 3], 0.0), -0.1, false), None);
        assert_eq!(run(&mut shut, [0.0; 3], &body([0.0; 3], 0.0), 5.0, true), None);
        assert!(wet.prop_vel < 12.0 && shut.prop_vel == low.prop_vel, "{wet:?}");
        // A light vehicle is not pushed harder than 100 m/s2.
        let mut light = body([0.0; 3], 0.0);
        light.mass = 20.0;
        assert!((run(&mut fresh(), [0.0; 3], &light, 5.0, false).unwrap() - 2000.0).abs() < 0.01);
        // Folded, it takes half its island's speed and pushes nothing.
        let mut net = Net::new(&[0], 1);
        net.islands[0].rps = 10.0;
        net.solve();
        let mut folded = RotorState { folded: true, ..fresh() };
        let forces = tick(&p, &mut folded, [0.0; 3], &body([0.0; 3], 0.0), 5.0, false, &mut net.slots[0]);
        assert!(forces.as_slice().is_empty() && folded.prop_vel == 5.0 && net.slots[0].demand == 20.0 && net.slots[0].mass == p.inertia);
        // It is shown turning by half its speed, times how fast its kind
        // turns.
        let p = rotor("aircraft_propeller", 4);
        let mut net = Net::new(&[0], 1);
        let mut state = RotorState { prop_vel: 12.0, ..RotorState::new(1.0) };
        tick(&p, &mut state, [0.0; 3], &body([0.0; 3], 0.0), 5.0, false, &mut net.slots[0]);
        assert!(state.render_rotation_vel == 12.0 && (state.prop_rot - 0.5 * 12.0 * 3.0 / 60.0).abs() < 1e-6);
    }

    #[test]
    fn thrust_falls_as_the_vehicle_gathers_speed() {
        let p = rotor("aircraft_propeller", 4);
        let at = |climb: f32, wind: V3| {
            let frame = body([0.0, climb * THRUST_DIRECTION, 0.0], 0.0);
            let mut state = RotorState { prop_vel: 20.0, ..RotorState::new(1.0) };
            inflow(&p, &mut state, &frame, wind);
            let push = tick(&p, &mut state, [0.0; 3], &frame, 5.0, false, &mut Slot::default());
            (state.inflow, push.thrust().unwrap().force[1] * THRUST_DIRECTION)
        };
        let (still, standing) = at(0.0, [0.0; 3]);
        let (meeting, going) = at(100.0, [0.0; 3]);
        assert!(still == 0.0 && (meeting + 100.0).abs() < 1e-4);
        // (1 - v / (c w))^2 of it.
        let left = 1.0 - 100.0 / (p.advance * 19.998);
        assert!((going / standing - left * left).abs() < 0.01 && going > 0.0, "{standing} {going}");
        // None when it goes as fast as the blades advance; and a wind from
        // ahead is as good as standing still.
        assert!(at(p.advance * 19.998, [0.0; 3]).1.abs() < 1.0);
        let (_, into_wind) = at(100.0, [0.0, 100.0 * THRUST_DIRECTION, 0.0]);
        assert!((into_wind - standing).abs() < 1.0);
        // With the blades pitched back the air's speed counts the other
        // way round.
        let mut back = RotorState { prop_vel: 20.0, collective: -1.0, ..RotorState::new(0.0) };
        inflow(&p, &mut back, &body([0.0, 30.0 * THRUST_DIRECTION, 0.0], 0.0), [0.0; 3]);
        assert!((back.inflow - 30.0).abs() < 1e-4);
    }

    /// The original's `air_plane` in flight (its state blocks in the
    /// recording `truth-air3`, 3.2 to 8 s): the island at 19.58 turns a
    /// second, the `aircraft_propeller` (four blades, pitch 1) left at 19.34
    /// after its load, going 40 to 55 m/s along its thrust. Step C gives
    /// that with the inertia of a loaded blade mesh, 35, and not with the
    /// 70 it would have without.
    #[test]
    fn the_originals_plane_settles_the_blades_inertia() {
        let p = rotor("aircraft_propeller", 4);
        assert!((p.inertia - 35.0).abs() < 1e-4);
        let left = |p: &RotorParams, speed: f32| {
            let mut slot = Slot { island: 0, flow: 19.58, ..Slot::default() };
            let mut state = RotorState { prop_vel: 19.34, inflow: -speed, ..RotorState::new(1.0) };
            tick(p, &mut state, [0.0; 3], &body([0.0; 3], 0.0), 5.0, false, &mut slot);
            state.prop_vel
        };
        for speed in [40.0, 45.0, 50.0, 55.0] {
            let ours = left(&p, speed);
            assert!((19.33..=19.37).contains(&ours), "{speed} m/s: {ours}");
            let unloaded = RotorParams { inertia: p.inertia * 2.0, ..p };
            assert!(left(&unloaded, speed) > 19.49, "{speed} m/s");
        }
        // Standing still, too, the heavier one would keep 19.5.
        assert!(left(&RotorParams { inertia: 70.0, ..p }, 0.0) > 19.49);
    }

    /// A motor and an emitter on one island, standing in the air at sea
    /// level, full throttle: the island's speed, the thrust and the load
    /// when they have settled.
    fn settled(motor: MotorParams, p: &RotorParams, blade_pitch: f32, collective: f32) -> (f32, f32, f32) {
        let mut net = Net::new(&[0, 0], 1);
        let (mut turning, mut state) = (MotorState::default(), RotorState::new(blade_pitch));
        let frame = body([0.0; 3], 0.0);
        let (mut thrust, mut load) = (0.0, 0.0);
        // A rotor's collective is its third input, a propeller's or a tail
        // rotor's its first.
        let inputs = if p.cyclic { [0.0, 0.0, collective] } else { [collective, 0.0, 0.0] };
        for _ in 0..4000 {
            net.solve();
            motor::tick(&motor, &mut turning, 1.0, false, &mut net.slots[0], &mut Infinite);
            inflow(p, &mut state, &frame, [0.0; 3]);
            let forces = tick(p, &mut state, inputs, &frame, 5.0, false, &mut net.slots[1]);
            thrust = forces.thrust().unwrap().force[1] * THRUST_DIRECTION;
            load = forces.load;
        }
        (net.islands[0].rps, thrust, load)
    }

    #[test]
    fn motor_and_rotor_settle_where_the_note_works_out() {
        if !BLADE_MESH_LOADED {
            return;
        }
        // flight.md 4.6: island speed and thrust, standing still.
        for (motor, name, blades, pitch, rps, kilonewtons) in [
            (MOTOR_MEDIUM, "aircraft_propeller", 4, 1.0, 19.715, 16.5),
            (MOTOR_SMALL, "aircraft_propeller", 4, 1.0, 13.78, 5.7),
            (MOTOR_LARGE, "large_rotor", 4, 1.0, 19.877, 10.6),
            (MOTOR_LARGE, "large_rotor", 4, 0.5, 19.894, 2.7),
            (MOTOR_MEDIUM, "tail_rotor", 4, 1.0, 19.846, 4.9),
            (MOTOR_MEDIUM, "tail_rotor", 2, 1.0, 19.873, 2.5),
            (MOTOR_LARGE, "rotor_coaxial_small", 3, 1.0, 19.886, 6.4),
            (MOTOR_MEDIUM, "fan_small", 4, 1.0, 19.790, 9.9),
            (MOTOR_MEDIUM, "fan_large", 4, 1.0, 19.715, 16.6),
        ] {
            // Rotors: the collective on blades that are flat by
            // themselves; the others: their own pitch of 1.
            let p = rotor(name, blades);
            let (turns, thrust, _) = if name.ends_with("_rotor") || name.starts_with("rotor") { settled(motor, &p, 0.0, pitch) } else { settled(motor, &p, pitch, 0.0) };
            eprintln!("vehicle motor {} with {name} of {blades} blades at pitch {pitch}: {turns:.3} turns a second, {:.2} kN", motor.max_force, thrust / 1000.0);
            assert!((turns - rps).abs() < 0.01 * rps && (thrust / 1000.0 - kilonewtons).abs() < 0.012 * kilonewtons + 0.05, "{name}: {turns} {thrust}");
        }
    }

    #[test]
    fn cyclic_moves_and_tilts_the_force() {
        // A rotor two metres above the centre of mass of a body whose +z
        // is its nose.
        let (flags, drive, flight) = kind("large_rotor");
        let p = RotorParams::new(flags, &drive, &flight, 4, &Mount::new([0, 8, 0], UPRIGHT, 0, [0.0; 3]));
        let frame = body([0.0; 3], 0.0);
        let felt = |roll: f32, pitch: f32| {
            let mut state = RotorState { prop_vel: 20.0, ..RotorState::new(1.0) };
            let forces = tick(&p, &mut state, [roll, pitch, 0.0], &frame, 5.0, false, &mut Slot::default());
            assert_eq!(state.cyclic, [roll.clamp(-1.0, 1.0), pitch.clamp(-1.0, 1.0)]);
            let push = *forces.thrust().unwrap();
            let lever = [0, 1, 2].map(|i| push.at[i] as f32);
            (push.force, lever, cross(lever, push.force))
        };
        let (straight, hub, none) = felt(0.0, 0.0);
        let up = straight[1];
        assert!(up * THRUST_DIRECTION > 5000.0 && hub == [0.0, 2.0, 0.0] && length(none) < 1e-3);
        // "Pitch": the force acts 4 m toward -z and leans 0.4 toward +z;
        // about the centre of mass, 2 m below the hub, that is a moment
        // of thrust * (4 + 0.4 * 2) about +x: the nose goes down.
        let (force, at, moment) = felt(0.0, 1.0);
        assert!(length(sub(at, [0.0, 2.0, -4.0 * CYCLIC_PITCH])) < 1e-5 && length(sub(force, [0.0, up, 0.4 * CYCLIC_PITCH * up])) < 0.01, "{force:?} {at:?}");
        assert!(length(sub(moment, [4.8 * CYCLIC_PITCH * up, 0.0, 0.0])) < 0.5, "{moment:?}");
        // "Roll": 4 m toward -x, leaning toward +x: a moment about -z,
        // the +x side goes down.
        let (force, at, moment) = felt(1.0, 0.0);
        assert!(length(sub(at, [-4.0 * CYCLIC_ROLL, 2.0, 0.0])) < 1e-5 && (force[0] - 0.4 * CYCLIC_ROLL * up).abs() < 0.01);
        assert!(length(sub(moment, [0.0, 0.0, -4.8 * CYCLIC_ROLL * up])) < 0.5, "{moment:?}");
        // Half of it for half the input, and no more than for 1.
        let (_, at, moment) = felt(-0.5, 0.0);
        assert!((at[0] - 2.0 * CYCLIC_ROLL).abs() < 1e-5 && (moment[2] - 2.4 * CYCLIC_ROLL * up).abs() < 0.5);
        assert_eq!(felt(0.0, 3.0), felt(0.0, 1.0));
        // A propeller has no cyclic: what would be its inputs is left
        // alone.
        let p = rotor("aircraft_propeller", 4);
        let mut state = RotorState { prop_vel: 20.0, ..RotorState::new(1.0) };
        let forces = tick(&p, &mut state, [-0.5, 1.0, 1.0], &frame, 5.0, false, &mut Slot::default());
        assert_eq!((state.collective, state.cyclic, forces.thrust().unwrap().at), (-0.5, [0.0; 2], [0.0; 3]));
    }

    #[test]
    fn a_coaxial_rotor_twists_its_vehicle() {
        if !BLADE_MESH_LOADED {
            return;
        }
        // flight.md 4.6: on a large motor, three blades, full pitch:
        // 6.4 kN and a couple of 5.8 kN m.
        let p = rotor("rotor_coaxial_small", 3);
        let (_, thrust, load) = settled(MOTOR_LARGE, &p, 0.0, 1.0);
        let mut state = RotorState { prop_vel: 19.886, ..RotorState::new(0.0) };
        let frame = body([0.0; 3], 0.0);
        let forces = tick(&p, &mut state, [0.0, 0.0, 1.0], &frame, 5.0, false, &mut Slot::default());
        let [up, one, other] = forces.as_slice() else { panic!("{forces:?}") };
        let lever = |push: &Push| [0, 1, 2].map(|i| push.at[i] as f32);
        let moment = add(cross(lever(one), one.force), cross(lever(other), other.force));
        eprintln!("vehicle rotor_coaxial_small of 3 blades on a large motor: {:.2} kN, load {load:.3}, couple {:.2?} kN m", thrust / 1000.0, moment.map(|m| m / 1000.0));
        // Two opposite forces a metre either side of the hub: no push,
        // and a moment of 1600 * load about the rotor's axis, against it.
        assert!(length(add(one.force, other.force)) < 1e-3 && (lever(one)[2] - 1.0).abs() < 1e-6 && (lever(other)[2] + 1.0).abs() < 1e-6);
        assert!((moment[1] + 1600.0 * forces.load * COUPLE_DIRECTION).abs() < 1.0 && moment[0].abs() < 1e-3 && moment[2].abs() < 1e-3, "{moment:?}");
        assert!((moment[1].abs() - 5800.0).abs() < 100.0 && up.force[1] * THRUST_DIRECTION > 6000.0 && one.wake == Wake::Never);
        // It goes by speed times pitch, less when the blades are nearly
        // flat, and the other way for a part mirrored once.
        let twist = |collective: f32, mirror: u8| {
            let (flags, drive, flight) = kind("rotor_coaxial_small");
            let p = RotorParams::new(flags, &drive, &flight, 3, &Mount::new([0, 0, 0], UPRIGHT, mirror, [0.0; 3]));
            let mut state = RotorState { prop_vel: 19.886, ..RotorState::new(0.0) };
            let forces = tick(&p, &mut state, [0.0, 0.0, collective], &frame, 5.0, false, &mut Slot::default());
            let pushes = forces.as_slice();
            add(cross(lever(&pushes[1]), pushes[1].force), cross(lever(&pushes[2]), pushes[2].force))[1]
        };
        let full = twist(1.0, 0);
        assert!((twist(0.5, 0) / full - 0.5 * 0.6).abs() < 0.01 && (twist(1.0, 1) + full).abs() < 1.0 && (twist(1.0, 3) - full).abs() < 1.0);
        assert!((twist(-1.0, 0) / full + 0.9).abs() < 0.01);
        // In thinner air, less; a single rotor has none at all.
        let high = tick(&p, &mut RotorState { prop_vel: 19.886, collective: 1.0, ..RotorState::new(0.0) }, [0.0, 0.0, 1.0], &body([0.0; 3], 5000.0), 5.0, false, &mut Slot::default());
        assert!((high.as_slice()[1].force[0] / one.force[0] - 0.529).abs() < 0.001);
        let single = tick(&rotor("large_rotor", 4), &mut RotorState { prop_vel: 20.0, ..RotorState::new(1.0) }, [0.0; 3], &frame, 5.0, false, &mut Slot::default());
        assert_eq!(single.as_slice().len(), 1);
    }

    #[test]
    fn the_blades_body_is_bullets_compound() {
        // read_aero.md 4.6: an aircraft_propeller of four blades at the
        // default blade_length, 10 kg: the box around them is 3 x 0.125 x
        // 3 m, so 15 kg m2 about the axis and 7.5 across it.
        let (flags, drive, _) = kind("aircraft_propeller");
        let mount = |mirror| Mount::new([0, 0, 0], UPRIGHT, mirror, [0.0; 3]);
        let b = RotorBlades::of(flags, &drive, 0.5, 4, &mount(0)).expect("blades");
        assert!((b.length - 1.25).abs() < 1e-6);
        let i = b.inertia(10.0);
        assert!((i[1] - 15.0).abs() < 1e-3 && (i[0] - 7.513).abs() < 1e-3 && (i[2] - 7.513).abs() < 1e-3, "{i:?}");
        // The middle: four fifths of their height for four blades, half of
        // it for the last one left.
        let high = RotorBlades { height: 0.5, ..b };
        let (four, one) = (high.active_centroid(0b1111).unwrap(), high.active_centroid(0b0001).unwrap());
        assert!((four[1] - 0.4).abs() < 1e-6 && four[0].abs() < 1e-6 && four[2].abs() < 1e-6, "{four:?}");
        assert!((one[1] - 0.25).abs() < 1e-6 && (one[0] + 0.5 * (1.25 * 0.5 + 0.25)).abs() < 1e-6, "{one:?}");
        // Two blades: long and thin, 3 x 0.125 x 0.5.
        let two = RotorBlades::of(flags, &drive, 0.5, 2, &mount(0)).unwrap().inertia(10.0);
        assert!((two[1] - 10.0 / 12.0 * (9.0 + 0.25)).abs() < 1e-3 && (two[0] - 10.0 / 12.0 * (0.015625 + 0.25)).abs() < 1e-3, "{two:?}");
        // The motor: -(s1 render rotation_speed m sy) about the part's own
        // y: a mirror in x or z turns it round, one in y twice.
        assert_eq!(b.speed(19.0), -57.0);
        let once = RotorBlades::of(flags, &drive, 0.5, 4, &mount(1)).unwrap();
        let y = RotorBlades::of(flags, &Attributes { force_emitter_blade_height: 0.5, ..drive.clone() }, 0.5, 4, &mount(2)).unwrap();
        assert_eq!((once.speed(19.0), y.speed(19.0), y.axis, y.height), (57.0, -57.0, [0.0, 1.0, 0.0], -0.5));
        // Every class-2 part without 0x80000 has a body - a water
        // propeller with adjustable blades (`propeller_pitch*`, flags 7)
        // too - and a pusher along z mirrored in z has s1 = -1.
        let water = Attributes { force_emitter_blade_physics_length: 0.27, force_dir: [0.0, -1.0, 0.0], ..drive.clone() };
        assert!(RotorBlades::of(7, &water, 0.5, 4, &mount(0)).is_some() && RotorBlades::of(0x8_0003, &water, 0.5, 4, &mount(0)).is_none());
        let along_z = Attributes { force_dir: [0.0, 0.0, 1.0], ..drive.clone() };
        assert_eq!(RotorBlades::of(7, &along_z, 0.5, 4, &mount(4)).unwrap().sign, 1.0);
        assert_eq!(RotorBlades::of(7, &along_z, 0.5, 4, &mount(5)).unwrap().sign, -1.0);
    }

    /// Where the blades of a mirrored part stand and which one is lost
    /// where one is hit, as `sub_1402A4A30` and `sub_1404033B0` of v1.15.33
    /// have them: laid in the part's unmirrored frame, half a turn on when
    /// mirrored in x, and told without that half turn.
    #[test]
    fn a_mirrored_rotors_blades_stand_and_fall_as_the_originals() {
        let (flags, drive, _) = kind("large_rotor");
        for mirror in 0..8u8 {
            for n in [2u32, 3, 4, 5] {
                let b = RotorBlades::of(flags, &drive, 0.5, n, &Mount::new([0; 3], UPRIGHT, mirror, [0.0; 3])).unwrap();
                let all = (1u32 << n) - 1;
                let half = if mirror & 1 != 0 { PI } else { 0.0 };
                let r = -(b.length * 0.5 + BLADE_ROOT);
                for (i, (at, _)) in b.blades().enumerate() {
                    let a = TAU / n as f32 * i as f32 + half;
                    let theirs = [r * a.cos(), 0.0, -r * a.sin()];
                    assert!((0..3).all(|k| (at[k] - theirs[k]).abs() < 1e-4), "t={mirror} n={n} blade {i}: {at:?} {theirs:?}");
                    // With an even number the one across; with an odd one
                    // the point is between two.
                    if mirror & 1 == 0 {
                        assert_eq!(b.blade_at(all, at), Some(i as u32), "t={mirror} n={n}");
                    } else if n % 2 == 0 {
                        assert_eq!(b.blade_at(all, at), Some((i as u32 + n / 2) % n), "t={mirror} n={n}");
                    }
                }
            }
        }
        // With blade 0 gone the middle of the rest is over on the side of
        // blade 2, which a mirror in x puts at -x and one in z leaves.
        let middle = |mirror| RotorBlades::of(flags, &drive, 0.5, 4, &Mount::new([0; 3], UPRIGHT, mirror, [0.0; 3])).unwrap().active_centroid(0b1110).unwrap()[0];
        assert!(middle(0) > 0.1 && middle(4) == middle(0) && (middle(1) + middle(0)).abs() < 1e-5, "{} {}", middle(0), middle(1));
    }
}
