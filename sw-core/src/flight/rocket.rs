//! Rockets (class 47): solid ones with their fuel islands and fins, and
//! the liquid engine.
//!
//! A solid rocket is a nozzle and the fuel bodies coupled to it
//! (`flight.md`, 6; one tick function, `sub_140349C40`, step B). Together
//! they are an *island* with one number of fuel units - 20 000 for each
//! `d0 * d1 * d0` of every part - and the nozzle alone burns it: so many
//! units a tick, by its size and its `burn_rate`, and each unit burnt in
//! a tick is 60 N for that tick. **One unit is one newton second.** More
//! bodies burn longer, not harder. "Trigger" is a latch: once lit, a
//! rocket burns out.
//!
//! Nothing gets lighter: the fuel's weight is one more force, downward,
//! on every part of the island, that fades as the fuel goes. Fins are two
//! crossed plates of the kind wings are made of.
//!
//! Without the game's space DLC a solid rocket's thrust thins with the
//! air; with it, it does not - and only with it do liquid engines work at
//! all. The flag is a parameter here; it is the server's setting.

use crate::drive::attributes::Attributes;
use crate::drive::{add, dot, length, limited, scale, sub, turned, BodyFrame, Electricity, Mount, Push, V3};
use crate::flight::air::{air, fading, AIR_SPEED_THRESHOLD};
use crate::flight::attributes::Attributes as Flight;
use crate::space::Wake;

/// Which way a positive value on a fin's channel turns its plates: 1, as
/// read [D] in `sub_140349C40`: the plate's place follows `0.1 * channel`
/// (negated by the sign flags `comp+1916` / `+1917`, 0x14034C282..
/// 0x14034C2E4), its angle is `rotation(place)` (0x14034C3D8..0x14034C418),
/// and the plates' normals are the row vectors `(1, 0, 0)` and `(0, 0, 1)`
/// times `[c s 0; -s c 0; 0 0 1]` and `[1 0 0; 0 c s; 0 -s c]`
/// (0x14034C652..0x14034C862): `(c, s, 0)` and `(0, -s, c)` in the part's
/// frame, then `C` and the body (`sub_1400CD240`, 0x14034C59D).
pub const FIN_DIRECTION: f32 = 1.0;
/// Which way a positive gimbal input leans a liquid engine's thrust: 1, as
/// read [D] in `sub_140349C40`. The direction is the row vector `sy *
/// force_dir` (0x14034ACE2) times `Rx(-0.1 * "Gimbal Z")` (`comp+624`, the
/// first number input `+552`), then `Rz(-0.1 * "Gimbal X")` (`comp+628`),
/// then the definition's matrix `def+1920`, `C` and the body: the product
/// `Rx Rz Def C B` of `sub_1400CD240(out, a, b) = b a` (0x14034AC98..
/// 0x14034ACC4; the two middle operands are lost by the decompiler and
/// taken to be the previous products [I]). The row matrices are
/// right-handed rotations by their angle. So "Gimbal Z" leans the push of
/// `(0, -1, 0)` toward the engine's +z, "Gimbal X" toward its -x. The
/// definition's matrix `def+1920` is taken as the identity: the game's
/// three liquid engines state no transform [?].
pub const GIMBAL_DIRECTION: f32 = 1.0;

/// Fuel units for each `d0 * d1 * d0` of an island's parts (0x1409AE0C4;
/// 0x1409AE084 in 1.15.27).
const UNITS: f32 = 20_000.0;
/// Units a nozzle burns each tick for each `d0 * d0` at a `burn_rate` of
/// 1 (0x1409AE01C; 0x1409ADFDC in 1.15.27); one more is always burnt.
const BURN: f32 = 400.0;
/// Newtons for the tick, for each unit burnt in it (0x1409ADF78).
const THRUST: f32 = 60.0;
/// The most a rocket accelerates its vehicle, in m/s2 (0x1409AE054): a
/// bare small rocket of 10 kg gets 10 kN of its 24.
const THRUST_MOST: f32 = 1000.0;
/// What a damaged part spills each tick, for each `d0 * d1 * d0`.
const SPILL: u32 = 100;
/// The fuel's weight: m/s2, and the most of it the force's limit lets
/// through.
const WEIGHT: f32 = 10.0;
const WEIGHT_MOST: f32 = 100.0;

/// The fuel of a solid rocket: the `r_island` of a vehicle's state.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Island {
    /// The nozzle's `fuel_factor`: it scales the capacity and the fuel's
    /// weight.
    pub fuel_factor: f32,
    /// How many units there were to burn.
    pub fuel_capacity: u32,
    /// The sum of `d0 * d1 * d0` over the nozzle and the fuel bodies and
    /// fins coupled to it; never used again once the capacity is made of
    /// it.
    pub fuel_count: u32,
    pub fuel_burned: u32,
}

impl Island {
    /// The island of a nozzle on a first spawn: `parts` are the
    /// `door_side_dist` and `door_up_dist` (`d0`, `d1`) of the nozzle
    /// itself and of every part of `rocket_type` 1 coupled to it. A
    /// second nozzle among them is a plain member: it adds nothing and
    /// never fires.
    pub fn new(fuel_factor: f32, parts: impl IntoIterator<Item = (u32, u32)>) -> Island {
        let fuel_count = parts.into_iter().map(|(d0, d1)| d0 * d1 * d0).sum();
        let mut island = Island { fuel_factor, fuel_capacity: 0, fuel_count, fuel_burned: 0 };
        island.fill();
        island
    }

    /// The fuel the island wants: `(float)fuel_count * fuel_factor`
    /// (`mov eax, [isl+8]; cvtsi2ss xmm7, rax; mulss xmm7, [comp+1960]`,
    /// 1.15.27 0x1404E5C9E..0x1404E5CB5). Negative for a negative factor.
    pub fn need(&self) -> f32 {
        self.fuel_count as f32 * self.fuel_factor
    }

    /// What the completion of a spawn does (`sub_1404E45B0`, 1.15.27
    /// 0x1404E5DCA..0x1404E5DE7) when nothing is taken from a store: the
    /// capacity `need * 20000`, cut with `cvttss2si rbx, xmm7` - to 64
    /// bits - of which the low 32 are kept. A negative factor (XML-edited)
    /// so gives `2^32 - |need| * 20000` units, which the tick compares
    /// unsigned (`jae`): all but endless fuel. Beyond 2^63, and for NaN,
    /// the conversion's 0x8000000000000000 keeps 0.
    pub fn fill(&mut self) {
        self.fuel_capacity = low_bits(self.need() * UNITS);
    }

    /// The same for a player's spawn that pays for its fuel (the branch at
    /// 0x1404E5CC6..0x1404E5DC7, without `infinite_money`): what the tile's
    /// `store` of rocket fuel can give. The need is rounded
    /// (`floorf(need * (0 / need + 1) + 0.5)`, `cvttss2si eax` - to 32
    /// bits), the smaller of it and the store taken **signed** (`cmp eax,
    /// ebx; cmovl`), so a negative need passes as it is, and only a
    /// positive amount is taken from the store. Returns what is left in
    /// the store and whether the need was more than it held (`comiss xmm7,
    /// store; cmova`: the spawn's flag of fuel missing).
    pub fn fill_from_store(&mut self, store: u32) -> (u32, bool) {
        let need = self.need();
        let short = need > store as f32;
        let rounded = cvtt_i32((need * (0.0 / need + 1.0) + 0.5).floor());
        let got = if rounded < store as i32 { rounded } else { store as i32 };
        self.fuel_capacity = low_bits(got as f32 * UNITS);
        (if got > 0 { store - got as u32 } else { store }, short)
    }

    /// What a workbench return gives the tile's solid-fuel stock (`+56`)
    /// for this rocket (`sub_1405FD1D0`, only without `infinite_money`):
    /// `(int)ceilf((float)(capacity - burned) / 20000.0)`, the difference
    /// unsigned. The island keeps its fuel: the original clears nothing.
    pub fn warehouse_return(&self) -> u32 {
        let left = self.fuel_capacity.wrapping_sub(self.fuel_burned) as f32;
        ((f64::from(left) / f64::from(UNITS)) as f32).ceil() as i32 as u32
    }

    pub fn remaining(&self) -> u32 {
        self.fuel_capacity.saturating_sub(self.fuel_burned)
    }

    /// A damaged member spills fuel without thrust: each tick, for each
    /// such part, with its `d0` and `d1` (1.15.27 0x14034C20D..0x14034C25C:
    /// 32-bit `imul`s and `add`, then the smaller of it and the capacity,
    /// unsigned).
    pub fn spill(&mut self, d0: u32, d1: u32) {
        let spilt = d0.wrapping_mul(d1).wrapping_mul(d0).wrapping_mul(SPILL);
        self.fuel_burned = self.fuel_capacity.min(self.fuel_burned.wrapping_add(spilt));
    }
}

/// `cvttss2si r64` and the low 32 bits of it, as the original stores a
/// count it made 64 bits wide into a 32-bit field: toward zero, a negative
/// number wraps, and what does not fit 64 bits (or NaN) is
/// 0x8000000000000000, whose low half is 0.
pub fn low_bits(x: f32) -> u32 {
    const TOP: f32 = 9_223_372_036_854_775_808.0;
    if x.is_nan() || !(-TOP..TOP).contains(&x) {
        0
    } else {
        x as i64 as u32
    }
}

/// `cvttss2si r32`: toward zero, and 0x80000000 for what does not fit (or
/// NaN).
fn cvtt_i32(x: f32) -> i32 {
    if x.is_nan() || !(-2_147_483_648.0..2_147_483_648.0).contains(&x) {
        i32::MIN
    } else {
        x as i32
    }
}

/// A nozzle as built.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NozzleParams {
    /// Its origin from the body's centre of mass, in the body's frame:
    /// where the thrust acts.
    pub position: V3,
    /// Which way it pushes its vehicle, in the body's frame: against the
    /// definition's `force_dir` - its -y - whatever is mirrored.
    pub direction: V3,
    /// Units burnt each tick: `400 * burn_rate * d0 * d0`, cut to a whole
    /// number, and one. A negative `burn_rate` wraps to a huge number:
    /// the nozzle then burns all that is left in one tick.
    pub per_tick: u32,
}

impl NozzleParams {
    /// `burn_rate` is what the vehicle states for the component (1 when
    /// it states none).
    pub fn new(drive: &Attributes, flight: &Flight, burn_rate: f32, mount: &Mount) -> NozzleParams {
        let d0 = flight.door_side_dist as f32;
        NozzleParams {
            position: mount.position,
            direction: mount.turn(scale(drive.force_dir, -1.0)),
            // `cvttss2si rax, xmm1; inc eax` (1.15.27 0x14034A1F3): 64 bits
            // wide, the low 32 kept and one added to them; then the
            // smaller of it and what is left, unsigned (`cmovb`).
            per_tick: low_bits(d0 * burn_rate * d0 * BURN).wrapping_add(1),
        }
    }

    /// The thrust it burns with, in newtons, before the air and the
    /// force's limit have their say.
    pub fn thrust(&self) -> f32 {
        self.per_tick as f32 * THRUST
    }
}

/// A nozzle as it is.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct NozzleState {
    /// `triggered`: lit. Never cleared.
    pub triggered: bool,
    /// `output_float_1`, "Fuel Remaining": in units, as the tick found
    /// it.
    pub fuel_remaining: f32,
}

/// One tick of the nozzle that an island was made for (`rocket_type` 0;
/// step B). `trigger` is its on/off input, `inside` whether it sits in a
/// closed compartment of the hull - which only keeps it from being lit -
/// and `space_dlc` the server's setting: without it the thrust thins with
/// the air at the body's centre of mass.
pub fn nozzle(p: &NozzleParams, state: &mut NozzleState, trigger: bool, inside: bool, island: &mut Island, body: &BodyFrame, space_dlc: bool) -> Option<Push> {
    state.fuel_remaining = island.remaining() as f32;
    if !state.triggered && trigger && !inside {
        state.triggered = true;
    }
    if !state.triggered || island.fuel_burned >= island.fuel_capacity {
        return None;
    }
    // The last tick burns what is left.
    let burnt = p.per_tick.min(island.remaining());
    island.fuel_burned += burnt;
    // Each component `(burnt * d_i) * 60`, then `air * F_i` without the
    // DLC (0x14034A3DF..0x14034A467).
    let mut force = body.turn(p.direction).map(|d| burnt as f32 * d * THRUST);
    if !space_dlc {
        let thin = air(body.mass_height());
        force = force.map(|f| thin * f);
    }
    Some(Push { force: limited(force, THRUST_MOST, body.mass), at: body.point(body.turn(p.position)), wake: Wake::Always })
}

/// Whether a nozzle shows its flame, and how strongly, 0 to 1: what
/// clients work out themselves from the state they are given.
pub fn burning(state: &NozzleState, island: &Island) -> Option<f32> {
    (state.triggered && island.fuel_capacity != island.fuel_burned).then(|| (island.remaining() as f32 / 100.0).min(1.0))
}

/// The weight of the fuel in one part of an island - nozzle, body or
/// fins - as a force at the body's centre of mass: `fuel_factor` kg for
/// each of the part's `voxels` when full, fading as the island burns, and
/// with the height `y` of the part. Nothing when the island is empty.
/// `centre` is the body's centre of mass from the origin of the grid, in
/// the body: the original hands `sub_1400F82C0` a lever of (0, 0, 0)
/// (`[rbp-0x40]` zeroed, 1.15.27 0x14034CD9C..0x14034CDD5), the body's
/// centre of mass, while the frame's own point is the grid's origin.
/// Nothing makes the part heavier: class 47 keeps the base `get_mass`
/// (vt+664, `def+640`) and is no extra mass (vt+776). A negative factor
/// turns the weight into a lift.
pub fn fuel_weight(island: &Island, voxels: u32, y: f64, centre: V3, body: &BodyFrame) -> Option<Push> {
    if island.fuel_capacity == 0 || island.fuel_burned >= island.fuel_capacity {
        return None;
    }
    // `((ff * -10) * voxels) * (remaining / capacity) * fade` (0x14034CCE9..
    // 0x14034CD31), both counts unsigned to float.
    let left = island.remaining() as f32 / island.fuel_capacity as f32;
    let weight = island.fuel_factor * -WEIGHT * voxels as f32 * left * fading(y);
    Some(Push { force: limited([0.0, weight, 0.0], WEIGHT_MOST, body.mass), at: body.point(body.turn(centre)), wake: Wake::Never })
}

/// The fins of a rocket part (`solid_rocket_*_fins`) as built: two plates
/// through the part's y, one with its normal along the part's x and one
/// along its z.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FinParams {
    /// The part's origin from the body's centre of mass, in the body's
    /// frame: where the force acts.
    pub position: V3,
    /// The part's x, y and z in the body's frame, as it is turned;
    /// mirroring does not count here.
    pub axes: [V3; 3],
    /// How far the plates turn, in radians (`dynamic_min_rotation`,
    /// `dynamic_max_rotation`: 45 degrees either way).
    pub least: f32,
    pub most: f32,
    /// `rudder_surface_area` (`def+3732`).
    pub area: f32,
    /// The `fin_factor` the vehicle states (`comp+2056`).
    pub fin_factor: f32,
    /// Whether the first and the second channel are negated: for a part
    /// mirrored in y or x but not both, and in y or z but not both.
    pub reversed: [bool; 2],
}

impl FinParams {
    pub fn new(drive: &Attributes, fin_factor: f32, mount: &Mount) -> FinParams {
        let (x, y, z) = (mount.mirrored(0), mount.mirrored(1), mount.mirrored(2));
        FinParams {
            position: mount.position,
            axes: [mount.turn([1.0, 0.0, 0.0]), mount.turn([0.0, 1.0, 0.0]), mount.turn([0.0, 0.0, 1.0])],
            least: drive.dynamic_min_rotation,
            most: drive.dynamic_max_rotation,
            area: drive.rudder_surface_area,
            fin_factor,
            reversed: [y ^ x, y ^ z],
        }
    }
}

/// Fins as they are.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct FinState {
    /// Where the two plates are, -1 to 1.
    pub positions: [f32; 2],
    /// Their angles, in radians.
    pub angles: [f32; 2],
}

/// The fins' strength per kilogram of their body (0x1409AD240), the most
/// of it (0x1409AD304), how many times stronger in water (0x1409ADE50),
/// newtons per unit of area (0x1409ADE9C), and the most they accelerate
/// their vehicle (0x1409ADF98).
const FIN_STRENGTH: f32 = 3e-5;
const FIN_STRENGTH_MOST: f32 = 0.01;
const FIN_WATER: f32 = 8.0;
const FIN_AREA: f32 = 10.0;
const FIN_MOST: f32 = 80.0;
/// A channel's value is a tenth of a full turn of the plate: 10 on the
/// channel is 45 degrees.
const FIN_CHANNEL: f32 = 0.1;
/// Electricity wanted for each unit a plate is asked to turn: 0.099999994,
/// one step under 0.1f (0x14034C306), as the rudder's.
const FIN_DRAW: f32 = crate::drive::rudder::DRAW;

/// One tick of a part with fins. `channels` are the first two numbers of
/// its composite input ("Yaw", "Pitch"); `height` is how far its origin
/// is above the water; `inside` whether it sits in a closed compartment
/// of the hull. Powered, the plates are where they are asked at once;
/// without, they stay, and still push: against the speed the air has
/// across them, above 15 m/s.
pub fn fins(
    p: &FinParams,
    state: &mut FinState,
    channels: [f32; 2],
    damaged: bool,
    body: &BodyFrame,
    height: f32,
    wind: V3,
    inside: bool,
    electricity: &mut impl Electricity,
) -> Option<Push> {
    for i in 0..2 {
        let asked = if damaged { 0.0 } else { channels[i] * FIN_CHANNEL * FIN_DIRECTION };
        // `fminf(fmaxf(x * (flag ? -1 : 1), -1), 1)` (0x14034C2E0): no
        // number is -1.
        let wanted = crate::drive::bounded(asked * if p.reversed[i] { -1.0 } else { 1.0 }, -1.0, 1.0);
        let change = wanted - state.positions[i];
        let need = change.abs() * FIN_DRAW;
        if need > 0.0 {
            state.positions[i] = crate::drive::bounded(electricity.consume(need) / need, 0.0, 1.0) * change + state.positions[i];
        }
        // `((place + 1) * 0.5) * (most - least) + least`, then bounded by
        // `fminf(fmaxf(angle, least), most)` (0x14034C3D8..0x14034C418).
        state.angles[i] = crate::drive::rudder::rotation(p.least, p.most, state.positions[i]);
    }
    if inside {
        return None;
    }
    let rel = body.turn(p.position);
    let at = body.point(rel);
    let through = sub(body.velocity_at(rel), wind);
    let over = (length(through) - AIR_SPEED_THRESHOLD).max(0.0);
    if over <= 0.0 {
        return None;
    }
    let [x, y, z] = p.axes;
    let (s1, c1) = state.angles[0].sin_cos();
    let (s2, c2) = state.angles[1].sin_cos();
    // The first plate's normal is the part's x, turned about its z; the
    // second's the part's z, turned about its x.
    let first = body.turn(add(scale(x, c1), scale(y, s1)));
    let second = body.turn(add(scale(y, -s2), scale(z, c2)));
    // `fminf(0.01, obj+8 * 3e-5)` - the mass of the part's own body
    // (0x14034C8F4) - eight times in the water (within a quarter of a
    // metre of it, `(0.25 - h) + (0.25 - h) > 0`), then times the air's
    // fading at the part (0x14034C90D).
    let wet = crate::drive::rudder::wetness(height) > 0.0;
    let strength = FIN_STRENGTH_MOST.min(body.body_mass * FIN_STRENGTH) * if wet { FIN_WATER } else { 1.0 } * fading(at[1]);
    // Each plate's push, each component as the original multiplies it -
    // `(((-n_i * v) * k) * s) * fin_factor`, then `* (area * 10)` - and the
    // two added (0x14034CB26..0x14034CC64).
    let size = p.area * FIN_AREA;
    let plate = |n: V3| {
        let v = dot(through, n);
        n.map(|n| -n * v * strength * over * p.fin_factor * size)
    };
    let force = add(plate(first), plate(second));
    Some(Push { force: limited(force, FIN_MOST, body.mass), at, wake: Wake::Never })
}

/// A liquid engine (`rocket_type` 2) as built.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LiquidParams {
    /// How the vehicle has it.
    pub mount: Mount,
    /// The definition's `force_dir`: (0, -1, 0) for all three of the
    /// game's.
    pub force_dir: V3,
    /// Its full thrust in newtons: a thousand for each voxel of the
    /// definition - 63, 225 and 585 kN.
    pub thrust: f32,
    /// What it burns each tick at full throttle, in litres of oxygen; of
    /// hydrogen twice that.
    pub flow: f32,
    /// `voxel_count / 600` (0x14034A681).
    pub size: f32,
}

impl LiquidParams {
    pub fn new(drive: &Attributes, flight: &Flight, mount: &Mount) -> LiquidParams {
        let size = flight.voxel_count as f32 / 600.0;
        LiquidParams { mount: *mount, force_dir: drive.force_dir, thrust: 600_000.0 * size, flow: size * 0.05, size }
    }
}

/// A liquid engine as it is.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct LiquidState {
    /// What it last took of "Gimbal Z" and "Gimbal X", -1 to 1, and of
    /// "Throttle", 0 to 1.
    pub gimbal: [f32; 2],
    pub throttle: f32,
    /// How much of its full thrust it last gave; it burns visibly while
    /// this is more than a thousandth.
    pub factor: f32,
    /// The flow it burnt in its last tick (`v101` of 0x14034A759): twice
    /// this of hydrogen, this of oxygen, which the tanks' totals lose as
    /// well (0x14034A77C, 0x14034A79C).
    pub burnt: f32,
}

/// Radians a liquid engine's thrust leans for each unit of gimbal input
/// (0x1409AE25C).
const GIMBAL: f32 = 0.1;

/// One tick of a liquid engine. It does nothing at all without the space
/// DLC. `ignition` is its on/off input - no latch: it burns while that is
/// on - and `inputs` its number inputs in the definition's order: "Gimbal
/// Z", "Gimbal X", "Throttle". `tanks` are its two inner tanks, oxygen
/// and hydrogen (`comp+1044`, `comp+1128`), which the fluid network fills;
/// `None` for none known. With the game's infinite fuel it burns whatever
/// they hold and gives its throttle's thrust (0x14034A6CB..0x34A7C0). No
/// air, no electricity and no hull's compartment are asked about.
#[allow(clippy::too_many_arguments)]
pub fn liquid(
    p: &LiquidParams,
    state: &mut LiquidState,
    ignition: bool,
    inputs: [f32; 3],
    tanks: Option<&mut [f32; 2]>,
    infinite: bool,
    damaged: bool,
    body: &BodyFrame,
    space_dlc: bool,
) -> Option<Push> {
    let fuelled = tanks.as_ref().map_or(true, |tanks| tanks[0] > 0.0 && tanks[1] > 0.0);
    state.burnt = 0.0;
    if !space_dlc || !ignition || !(infinite || fuelled) {
        return None;
    }
    // `fminf(fmaxf(x, ..))` (0x14034A702..0x14034A720): no number is the
    // low end.
    state.gimbal = [crate::drive::bounded(inputs[0], -1.0, 1.0), crate::drive::bounded(inputs[1], -1.0, 1.0)];
    state.throttle = crate::drive::bounded(inputs[2], 0.0, 1.0);
    state.factor = match tanks {
        None => state.throttle,
        Some([oxygen, hydrogen]) => {
            let flow = (*hydrogen * 0.5).min(*oxygen).min(p.flow) * state.throttle;
            *hydrogen -= flow + flow;
            *oxygen -= flow;
            state.burnt = flow;
            if p.flow > 0.0 {
                flow / p.flow
            } else {
                0.0
            }
        }
    };
    if infinite {
        state.factor = state.throttle;
    }
    if damaged {
        return None;
    }
    // `force_dir` times the y mirror's sign (0x14034ACE2), leaned about
    // the part's x and then its z by the two inputs, then turned by the
    // part as it lies - no other mirror ([`GIMBAL_DIRECTION`]).
    let signs = p.mount.signs();
    let mut local = scale(p.force_dir, signs[1]);
    local = turned(local, [1.0, 0.0, 0.0], -GIMBAL * state.gimbal[0] * GIMBAL_DIRECTION);
    local = turned(local, [0.0, 0.0, 1.0], -GIMBAL * state.gimbal[1] * GIMBAL_DIRECTION);
    let direction = body.turn(p.mount.turn(local));
    // Each component `(size * (d_i * 600000)) * factor` (0x14034ADE0).
    let force = direction.map(|d| p.size * (d * 600_000.0) * state.factor);
    Some(Push { force: limited(force, THRUST_MOST, body.mass), at: body.point(body.turn(p.mount.position)), wake: Wake::Always })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::{Infinite, Unpowered};

    const UPRIGHT: [i32; 9] = [1, 0, 0, 0, 1, 0, 0, 0, 1];

    /// The game's nozzles and bodies (6.5): `d0`, `d1`.
    fn sized(d0: u32, d1: u32) -> (Attributes, Flight) {
        (Attributes { force_dir: [0.0, 1.0, 0.0], rudder_surface_area: 1.0, ..Attributes::default() }, Flight { door_side_dist: d0, door_up_dist: d1, rocket_type: 0, ..Flight::default() })
    }

    /// A nozzle at the body's centre of mass, its y down: it pushes up.
    fn nozzle_of(d0: u32, d1: u32, burn_rate: f32) -> NozzleParams {
        let (drive, flight) = sized(d0, d1);
        NozzleParams::new(&drive, &flight, burn_rate, &Mount::new([0, 0, 0], [1, 0, 0, 0, -1, 0, 0, 0, -1], 0, [0.0; 3]))
    }

    fn body(y: f64, mass: f32) -> BodyFrame {
        BodyFrame::new([0.0, y, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], mass)
    }

    #[test]
    fn a_workbench_return_gives_the_rockets_left_fuel_rounded_up() {
        // (int)ceilf((float)(capacity - burned) / 20000.0), unsigned.
        let island = |fuel_capacity, fuel_burned| Island { fuel_factor: 1.0, fuel_capacity, fuel_count: 0, fuel_burned };
        assert_eq!(island(50_000, 10_000).warehouse_return(), 2);
        assert_eq!(island(40_001, 0).warehouse_return(), 3);
        assert_eq!(island(0, 0).warehouse_return(), 0);
    }

    #[test]
    fn a_nozzle_burns_as_the_note_lists() {
        // flight.md 6.5: units a tick, thrust, capacity with one body,
        // ticks to burn it.
        for (d0, d1, units, thrust, capacity, ticks) in
            [(1, 1, 401, 24_060.0, 40_000, 100), (3, 3, 3601, 216_060.0, 1_080_000, 300), (5, 3, 10_001, 600_060.0, 3_000_000, 300), (7, 3, 19_601, 1_176_060.0, 5_880_000, 300)]
        {
            let p = nozzle_of(d0, d1, 1.0);
            let mut island = Island::new(1.0, [(d0, d1), (d0, d1)]);
            assert_eq!((p.per_tick, p.thrust(), island.fuel_capacity, island.fuel_count), (units, thrust, capacity, 2 * d0 * d1 * d0), "{d0}");
            let mut state = NozzleState::default();
            let frame = body(0.0, 1e6);
            let mut burnt = 0;
            while let Some(push) = nozzle(&p, &mut state, true, false, &mut island, &frame, false) {
                burnt += 1;
                // Up, at its origin, and rousing the body. The last tick
                // burns what is left.
                let full = burnt < ticks;
                assert!(push.force[0] == 0.0 && push.force[2] == 0.0 && push.wake == Wake::Always && push.at == [0.0; 3]);
                assert!(if full { push.force[1] == thrust } else { push.force[1] > 0.0 && push.force[1] < thrust }, "{d0} {burnt}: {push:?}");
            }
            assert_eq!((burnt, island.fuel_burned, island.remaining()), (ticks, capacity, 0), "{d0}");
        }
        // The presets: the missiles' nozzle at a burn rate of 0.6 with
        // six bodies and fins, and the space rocket's boosters.
        let missile = nozzle_of(1, 1, 0.6);
        assert_eq!((missile.per_tick, missile.thrust(), Island::new(1.0, [(1, 1); 7]).fuel_capacity), (241, 14_460.0, 140_000));
        let booster = nozzle_of(3, 3, 0.25);
        assert_eq!((booster.per_tick, Island::new(1.0, [(3, 3); 7]).fuel_capacity.div_ceil(booster.per_tick)), (901, 4196));
        // The fuel factor scales the capacity, and so the time.
        assert_eq!(Island::new(0.5, [(1, 1); 2]).fuel_capacity, 20_000);
    }

    /// The air is as thin as at the body's centre of mass (`a5+128`,
    /// `sub_14039DDD0`), not where the frame stands: a rocket dart of the
    /// lab, its centre 1.77 m under the grid's origin, was 0.02 % too slow.
    #[test]
    fn the_air_thins_by_the_height_of_the_centre_of_mass() {
        let p = nozzle_of(1, 1, 1.0);
        let push = |frame: &BodyFrame| {
            let mut island = Island::new(1.0, [(1, 1); 2]);
            nozzle(&p, &mut NozzleState::default(), true, false, &mut island, frame, false).unwrap().force[1]
        };
        let hung = BodyFrame { mass_centre: [0.0, -4000.0, 0.0], ..body(5000.0, 1e6) };
        assert_eq!(push(&hung), push(&body(1000.0, 1e6)));
        assert!(push(&hung) > push(&body(5000.0, 1e6)));
    }

    #[test]
    fn trigger_is_a_latch() {
        let p = nozzle_of(1, 1, 1.0);
        let mut island = Island::new(1.0, [(1, 1), (1, 1)]);
        let mut state = NozzleState::default();
        let frame = body(0.0, 100.0);
        // Not lit: nothing, and all the fuel is shown.
        assert_eq!(nozzle(&p, &mut state, false, false, &mut island, &frame, false), None);
        assert_eq!((state.triggered, state.fuel_remaining, burning(&state, &island)), (false, 40_000.0, None));
        // Inside a closed hull it cannot be lit.
        assert_eq!(nozzle(&p, &mut state, true, true, &mut island, &frame, false), None);
        // Lit, it burns on whatever the input does - also inside.
        assert!(nozzle(&p, &mut state, true, false, &mut island, &frame, false).is_some() && state.triggered);
        assert!(nozzle(&p, &mut state, false, true, &mut island, &frame, false).is_some());
        assert_eq!((island.fuel_burned, state.fuel_remaining, burning(&state, &island)), (802, 39_599.0, Some(1.0)));
        // Burnt out: no force, the latch stays, the flame is gone.
        island.fuel_burned = island.fuel_capacity - 50;
        assert_eq!(burning(&state, &island), Some(0.5));
        assert!(nozzle(&p, &mut state, false, false, &mut island, &frame, false).is_some_and(|push| (push.force[1] - 3000.0).abs() < 1e-3));
        assert_eq!(nozzle(&p, &mut state, true, false, &mut island, &frame, false), None);
        assert_eq!((state.triggered, state.fuel_remaining, burning(&state, &island)), (true, 0.0, None));
        // A light vehicle is not pushed harder than 1000 m/s2: a bare
        // small rocket of 10 kg gets 10 kN, and burns as fast.
        let mut island = Island::new(1.0, [(1, 1), (1, 1)]);
        let push = nozzle(&p, &mut NozzleState { triggered: true, ..NozzleState::default() }, false, false, &mut island, &body(0.0, 10.0), false).unwrap();
        assert!((push.force[1] - 10_000.0).abs() < 0.01 && island.fuel_burned == 401);
        // A damaged part spills fuel.
        island.spill(3, 3);
        assert_eq!(island.fuel_burned, 401 + 2700);
        island.spill(7, 3);
        island.spill(7, 3);
        island.spill(7, 3);
        assert_eq!(island.fuel_burned, 40_000);
    }

    #[test]
    fn without_the_space_dlc_thrust_thins_with_the_air() {
        let p = nozzle_of(1, 1, 1.0);
        let lit = || NozzleState { triggered: true, ..NozzleState::default() };
        let at = |y: f64, space_dlc: bool| {
            let mut island = Island::new(1.0, [(1, 1), (1, 1)]);
            let push = nozzle(&p, &mut lit(), false, false, &mut island, &body(y, 1000.0), space_dlc).unwrap();
            (push.force[1], island.fuel_burned)
        };
        assert_eq!((at(0.0, false), at(0.0, true)), ((24_060.0, 401), (24_060.0, 401)));
        // At 5 km: 0.529 of it, for the same fuel; nothing above 40 km.
        let (high, burnt) = at(5000.0, false);
        assert!((high / 24_060.0 - 0.529).abs() < 0.001 && burnt == 401);
        assert_eq!((at(45_000.0, false), at(5000.0, true), at(45_000.0, true)), ((0.0, 401), (24_060.0, 401), (24_060.0, 401)));
    }

    #[test]
    fn fuel_weighs_until_it_is_burnt() {
        // A medium body of 27 voxels in an island with a factor of 2: 54
        // kg of fuel, 540 N at sea level.
        let mut island = Island::new(2.0, [(3, 3), (3, 3)]);
        let frame = body(20.0, 500.0);
        let weight = |island: &Island, y: f64| fuel_weight(island, 27, y, [0.0; 3], &frame).map(|push| push.force[1]);
        let push = fuel_weight(&island, 27, 20.0, [0.0; 3], &frame).unwrap();
        assert_eq!((push.at, push.wake, push.force[0]), ([0.0, 20.0, 0.0], Wake::Never, 0.0));
        // At the body's centre of mass, not at the grid's origin the frame
        // stands for: a body whose centre is 4 m ahead of its origin, turned
        // a half turn about y, is weighed 4 m behind the origin.
        let turned = BodyFrame::new([0.0, 20.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0; 3], [0.0; 3], 500.0);
        let push = fuel_weight(&island, 27, 20.0, [0.0, 0.0, 4.0], &turned).unwrap();
        assert_eq!(push.at, [0.0, 20.0, -4.0]);
        assert!((weight(&island, 0.0).unwrap() + 540.0).abs() < 1e-3 && (weight(&island, 10_000.0).unwrap() + 405.0).abs() < 1e-3);
        assert_eq!(weight(&island, 40_000.0), Some(0.0));
        // Half burnt, half the weight; burnt out, none.
        island.fuel_burned = island.fuel_capacity / 2;
        assert!((weight(&island, 0.0).unwrap() + 270.0).abs() < 1e-3);
        island.fuel_burned = island.fuel_capacity;
        assert_eq!(weight(&island, 0.0), None);
        assert_eq!(fuel_weight(&Island::default(), 27, 0.0, [0.0; 3], &frame), None);
    }

    /// 1.15.27 0x1404E5DCF: `cvttss2si rbx` (64 bits), the low half kept.
    #[test]
    fn a_count_is_cut_to_64_bits_and_its_low_half_kept() {
        assert_eq!((low_bits(0.0), low_bits(40_000.0), low_bits(-0.9), low_bits(1.9)), (0, 40_000, 0, 1));
        // Negative numbers wrap, numbers past 2^32 lose their top.
        assert_eq!((low_bits(-60_000.0), low_bits(5e9)), (4_294_907_296, 705_032_704));
        // Past 2^63 and NaN: 0x8000000000000000, whose low half is 0.
        assert_eq!((low_bits(1e19), low_bits(-1e19), low_bits(f32::NAN), low_bits(f32::INFINITY)), (0, 0, 0, 0));
        assert_eq!((cvtt_i32(-2.5), cvtt_i32(3e9), cvtt_i32(f32::NAN)), (-2, i32::MIN, i32::MIN));
    }

    /// The players' "infinite booster": `fuel_factor` XML-edited below 0.
    /// The original fills `(int64)(count * factor * 20000)` into a u32 and
    /// burns while `burned < capacity` unsigned: 2^32 - 60 000 units for
    /// three small parts at -1, which a nozzle at `burn_rate` 3 (1201 a
    /// tick) burns for 3.6 million ticks, 16.5 hours. The weight of such
    /// fuel lifts.
    #[test]
    fn a_negative_fuel_factor_burns_almost_for_ever() {
        let mut island = Island::new(-1.0, [(1, 1); 3]);
        assert_eq!(island.fuel_capacity, 4_294_907_296);
        let p = nozzle_of(1, 1, 3.0);
        assert_eq!(p.per_tick, 1201);
        let mut state = NozzleState { triggered: true, ..NozzleState::default() };
        let frame = body(0.0, 100.0);
        for _ in 0..600 {
            let push = nozzle(&p, &mut state, false, false, &mut island, &frame, false).unwrap();
            assert_eq!(push.force[1], (1201.0 * 60.0f32).min(100_000.0));
        }
        assert_eq!((island.fuel_burned, burning(&state, &island)), (600 * 1201, Some(1.0)));
        assert_eq!(state.fuel_remaining, (4_294_907_296u32 - 599 * 1201) as f32);
        // Its fuel lifts: +10 N for each voxel, nearly full.
        let lift = fuel_weight(&island, 1, 0.0, [0.0; 3], &frame).unwrap();
        assert!((lift.force[1] - 10.0).abs() < 0.01, "{lift:?}");
        // A store gives nothing for it, and a signed min lets it through.
        let mut paid = Island { fuel_capacity: 0, ..island };
        assert_eq!(paid.fill_from_store(0), (0, false));
        assert_eq!(paid.fuel_capacity, 4_294_907_296);
        assert_eq!(paid.fill_from_store(500), (500, false));
        assert_eq!(paid.fuel_capacity, 4_294_907_296);
        // A positive need takes what the store has, and says when it was
        // short.
        let mut bought = Island::new(1.0, [(1, 1); 3]);
        assert_eq!(bought.fill_from_store(0), (0, true));
        assert_eq!(bought.fuel_capacity, 0);
        assert_eq!(bought.fill_from_store(2), (0, true));
        assert_eq!(bought.fuel_capacity, 40_000);
        assert_eq!(bought.fill_from_store(10), (7, false));
        assert_eq!(bought.fuel_capacity, 60_000);
        // A factor of 0: `0 / 0` is NaN, the rounding 0x80000000, the
        // capacity `-2^31 * 20000`, whose low half is 0.
        let mut none = Island::new(0.0, [(1, 1); 3]);
        assert_eq!((none.fill_from_store(9), none.fuel_capacity), ((9, false), 0));
    }

    /// A negative `burn_rate` wraps the units a tick to nearly 2^32: the
    /// nozzle burns all its island holds in one tick, bounded by the
    /// vehicle's 1000 m/s2.
    #[test]
    fn a_negative_burn_rate_burns_everything_at_once() {
        let p = nozzle_of(1, 1, -1.0);
        assert_eq!(p.per_tick, (-400i64 as u32).wrapping_add(1));
        let mut island = Island::new(1.0, [(1, 1), (1, 1)]);
        let mut state = NozzleState { triggered: true, ..NozzleState::default() };
        let push = nozzle(&p, &mut state, false, false, &mut island, &body(0.0, 1e9), false).unwrap();
        assert_eq!((push.force[1], island.remaining()), (40_000.0 * 60.0, 0));
        assert_eq!(nozzle(&p, &mut state, false, false, &mut island, &body(0.0, 1e9), false), None);
    }

    /// The fins of `solid_rocket_small_fins` at a `fin_factor` of 1, on a
    /// part that lies as its definition does.
    fn small_fins(mirror: u8) -> FinParams {
        let drive = Attributes { rudder_surface_area: 20.0, dynamic_min_rotation: -0.785398, dynamic_max_rotation: 0.785398, ..Attributes::default() };
        FinParams::new(&drive, 1.0, &Mount::new([0, 0, 0], UPRIGHT, mirror, [0.0; 3]))
    }

    #[test]
    fn fins_are_two_plates_across_the_air() {
        let p = small_fins(0);
        let moving = |velocity: V3| BodyFrame::new([0.0, 100.0, 0.0], [0.0, 0.0, 0.0, 1.0], velocity, [0.0; 3], 1000.0);
        let felt = |state: &mut FinState, channels: [f32; 2], velocity: V3| fins(&p, state, channels, false, &moving(velocity), 100.0, [0.0; 3], false, &mut Infinite);
        let thick = fading(100.0);
        // Straight along its y, the air passes along both plates.
        let mut state = FinState::default();
        let straight = felt(&mut state, [0.0; 2], [0.0, -100.0, 0.0]).unwrap();
        assert!(length(straight.force) < 1e-3 && straight.at == [0.0, 100.0, 0.0] && straight.wake == Wake::Never);
        // Sliding sideways at 10 m/s while going at 100: each plate takes
        // what crosses it, 2 N for each m/s across and each m/s above 15.
        let over = (10_100.0f32).sqrt() - 15.0;
        let slide = felt(&mut state, [0.0; 2], [10.0, -100.0, 0.0]).unwrap();
        assert!(length(sub(slide.force, [-2.0 * 10.0 * over * thick, 0.0, 0.0])) < 0.05, "{slide:?}");
        let slide = felt(&mut state, [0.0; 2], [0.0, -100.0, -10.0]).unwrap();
        assert!(length(sub(slide.force, [0.0, 0.0, 2.0 * 10.0 * over * thick])) < 0.05, "{slide:?}");
        // Nothing at 15 m/s or below.
        assert_eq!(felt(&mut state, [0.0; 2], [10.0, -10.0, 0.0]), None);
        // 10 on a channel is the plate fully over, 45 degrees, at once:
        // the first channel turns the first plate, which then stands
        // across the air and pushes the tail aside.
        let turn = felt(&mut state, [10.0, 0.0], [0.0, -100.0, 0.0]).unwrap();
        assert!((state.positions[0] - FIN_DIRECTION).abs() < 1e-6 && (state.angles[0] - 0.785398 * FIN_DIRECTION).abs() < 1e-6 && state.angles[1].abs() < 1e-7, "{state:?}");
        // The normal (cos, sin, 0) takes -100 sin of the air: 2 * 85 * 70.7
        // along it.
        let size = 2.0 * 85.0 * 100.0 * std::f32::consts::FRAC_1_SQRT_2 * thick;
        assert!(length(sub(turn.force, [size * std::f32::consts::FRAC_1_SQRT_2 * FIN_DIRECTION, size * std::f32::consts::FRAC_1_SQRT_2, 0.0])) < 1.0, "{turn:?}");
        // Half a channel's worth, the second plate; beyond 10 is 10.
        felt(&mut state, [0.0, -5.0], [0.0; 3]);
        assert!(state.positions[0].abs() < 1e-7 && (state.positions[1] + 0.5 * FIN_DIRECTION).abs() < 1e-6);
        felt(&mut state, [0.0, 99.0], [0.0; 3]);
        assert!((state.positions[1] - FIN_DIRECTION).abs() < 1e-6);
        // Without electricity they stay where they are - and still push;
        // damaged, they go straight.
        let held = fins(&p, &mut state, [0.0; 2], false, &moving([0.0, -100.0, 0.0]), 100.0, [0.0; 3], false, &mut Unpowered).unwrap();
        assert!((state.positions[1] - FIN_DIRECTION).abs() < 1e-6 && length(held.force) > 1000.0);
        fins(&p, &mut state, [10.0; 2], true, &moving([0.0; 3]), 100.0, [0.0; 3], false, &mut Infinite);
        assert_eq!(state.positions, [0.0; 2]);
        // In the water they are eight times as strong; inside a hull they
        // push nothing; a light body's are weaker; none of it above 40 km.
        let wet = fins(&p, &mut state, [0.0; 2], false, &moving([10.0, -100.0, 0.0]), 0.1, [0.0; 3], false, &mut Infinite).unwrap();
        assert!((wet.force[0] / (-2.0 * 10.0 * over * thick) - 8.0).abs() < 1e-3);
        assert_eq!(fins(&p, &mut state, [0.0; 2], false, &moving([10.0, -100.0, 0.0]), 100.0, [0.0; 3], true, &mut Infinite), None);
        let mut light = moving([10.0, -100.0, 0.0]);
        light.mass = 100.0;
        light.body_mass = 100.0;
        let weak = fins(&p, &mut state, [0.0; 2], false, &light, 100.0, [0.0; 3], false, &mut Infinite).unwrap();
        assert!((weak.force[0] / (-2.0 * 10.0 * over * thick) - 0.3).abs() < 1e-3);
        light.centre[1] = 41_000.0;
        assert!(length(fins(&p, &mut state, [0.0; 2], false, &light, 100.0, [0.0; 3], false, &mut Infinite).unwrap().force) == 0.0);
        // The wind counts.
        let blown = fins(&p, &mut state, [0.0; 2], false, &moving([0.0, -100.0, 0.0]), 100.0, [-10.0, 0.0, 0.0], false, &mut Infinite).unwrap();
        assert!((blown.force[0] + 2.0 * 10.0 * over * thick).abs() < 0.05);
        // Mirrored parts negate their channels: the first for x or y, the
        // second for z or y.
        assert_eq!([0, 1, 2, 4, 3, 6, 7].map(|m| small_fins(m).reversed), [[false; 2], [true, false], [true; 2], [false, true], [false, true], [true, false], [false; 2]]);
        // A fin factor scales them.
        let drive = Attributes { rudder_surface_area: 20.0, ..Attributes::default() };
        let half = FinParams::new(&drive, 0.5, &Mount::new([0, 0, 0], UPRIGHT, 0, [0.0; 3]));
        assert_eq!((half.area, half.fin_factor), (20.0, 0.5));
        // Told no number, a plate goes to -1, as the original's bound has it.
        let mut state = FinState::default();
        fins(&p, &mut state, [f32::NAN, 0.0], false, &moving([0.0; 3]), 100.0, [0.0; 3], false, &mut Infinite);
        assert_eq!(state.positions[0], -1.0);
    }

    /// The players' "glide fin" (`flight.md` 6.3, `read_aero.md` 4.12): a
    /// `solid_rocket_small_fins` whose `fin_factor` is edited in the file
    /// to -100 and that is set across the rocket, its z along the flight.
    /// The original reads the factor with no bound (`sub_140349430`, the
    /// float reader `sub_140709B70`, default 1) and multiplies it last
    /// (0x14034CB26..: `(((-n * v) * k) * s) * fin_factor`), so the second
    /// plate, now facing the air, pushes **along** the flight instead of
    /// against it: an engine with no fuel, held to 80 m/s2 of the vehicle.
    #[test]
    fn a_fin_with_a_negative_factor_set_across_pushes_along_the_flight() {
        let drive = Attributes { rudder_surface_area: 20.0, dynamic_min_rotation: -0.785398, dynamic_max_rotation: 0.785398, ..Attributes::default() };
        // A missile of 72 kg flying along +z; the fin lies as its body does
        // (its z along the missile), not as a rocket's fins do (their y).
        let glide = FinParams::new(&drive, -100.0, &Mount::new([0, 0, 0], UPRIGHT, 0, [0.0; 3]));
        let plain = FinParams::new(&drive, 1.0, &Mount::new([0, 0, 0], UPRIGHT, 0, [0.0; 3]));
        let missile = |velocity: V3| BodyFrame::new([0.0, 500.0, 0.0], [0.0, 0.0, 0.0, 1.0], velocity, [0.0; 3], 72.0);
        let push = |p: &FinParams, velocity: V3| fins(p, &mut FinState::default(), [0.0; 2], false, &missile(velocity), 500.0, [0.0; 3], false, &mut Unpowered).unwrap().force;
        let thick = fading(500.0);
        // k = 72 * 3e-5; at 16 m/s, 1 m/s over the threshold: 16 * k * 1 *
        // 100 * 200 forward - 691 N, 9.6 m/s2, under the bound.
        let slow = push(&glide, [0.0, 0.0, 16.0]);
        let k = 72.0f32 * 3e-5;
        assert!(slow[0] == 0.0 && slow[1] == 0.0 && (slow[2] - 16.0 * k * 1.0 * 100.0 * 200.0 * thick).abs() < 0.5, "{slow:?}");
        // Faster, it is the bound: 80 times the vehicle's mass, forward,
        // whichever way along its axis it flies.
        let fast = push(&glide, [0.0, 0.0, 120.0]);
        assert!((fast[2] - 80.0 * 72.0).abs() < 0.5 && fast[0] == 0.0, "{fast:?}");
        assert!((push(&glide, [0.0, 0.0, -120.0])[2] + 80.0 * 72.0).abs() < 0.5);
        // The same fin unedited drags, a hundredth as hard.
        let drag = push(&plain, [0.0, 0.0, 16.0]);
        assert!((drag[2] + slow[2] / 100.0).abs() < 1e-3, "{drag:?}");
        // Sliding sideways is pushed further sideways too (the first plate):
        // the bound takes the sum of both.
        let slid = push(&glide, [0.5, 0.0, 120.0]);
        assert!(slid[0] > 0.0 && (length(slid) - 80.0 * 72.0).abs() < 0.5, "{slid:?}");
    }

    #[test]
    fn a_liquid_engine_needs_the_space_dlc() {
        // The game's `liquid_rocket`: 225 voxels, pushing along its -y.
        let drive = Attributes { force_dir: [0.0, -1.0, 0.0], ..Attributes::default() };
        let flight = Flight { rocket_type: 2, voxel_count: 225, ..Flight::default() };
        let p = LiquidParams::new(&drive, &flight, &Mount::new([0, -8, 0], UPRIGHT, 0, [0.0; 3]));
        assert!((p.thrust - 225_000.0).abs() < 0.1 && (p.flow - 0.01875).abs() < 1e-7);
        let frame = body(30_000.0, 5000.0);
        let mut state = LiquidState::default();
        // Without the DLC, or without ignition: nothing.
        assert_eq!(liquid(&p, &mut state, true, [0.0, 0.0, 1.0], None, true, false, &frame, false), None);
        assert_eq!(liquid(&p, &mut state, false, [0.0, 0.0, 1.0], None, true, false, &frame, true), None);
        assert_eq!(state, LiquidState::default());
        // Infinite fuel: the throttle's share of 225 kN along the part's
        // -y, at its origin, whatever the height.
        let push = liquid(&p, &mut state, true, [0.0, 0.0, 0.4], None, true, false, &frame, true).unwrap();
        assert!(length(sub(push.force, [0.0, -90_000.0, 0.0])) < 0.1 && push.at == [0.0, 29_998.0, 0.0] && push.wake == Wake::Always, "{push:?}");
        assert_eq!((state.throttle, state.factor), (0.4, 0.4));
        // The gimbal leans it by a tenth of a radian for each unit.
        let lean = (0.1f32).sin() * 225_000.0;
        let push = liquid(&p, &mut state, true, [1.0, 0.0, 1.0], None, true, false, &frame, true).unwrap();
        assert!((push.force[2] - lean * GIMBAL_DIRECTION).abs() < 1.0 && push.force[0].abs() < 1e-2 && (length(push.force) - 225_000.0).abs() < 1.0, "{push:?}");
        let push = liquid(&p, &mut state, true, [0.0, -1.0, 1.0], None, true, false, &frame, true).unwrap();
        assert!((push.force[0] - lean * GIMBAL_DIRECTION).abs() < 1.0 && push.force[2].abs() < 1e-2 && state.gimbal == [0.0, -1.0], "{push:?}");
        // From its tanks: a litre of oxygen for two of hydrogen, and no
        // more thrust than what is there gives.
        let mut tanks = [1.0, 1.0];
        let push = liquid(&p, &mut state, true, [0.0, 0.0, 1.0], Some(&mut tanks), false, false, &frame, true).unwrap();
        assert!((tanks[0] - (1.0 - 0.01875)).abs() < 1e-6 && (tanks[1] - (1.0 - 0.0375)).abs() < 1e-6 && (push.force[1] + 225_000.0).abs() < 0.5);
        let mut low = [1.0, 0.01];
        let push = liquid(&p, &mut state, true, [0.0, 0.0, 1.0], Some(&mut low), false, false, &frame, true).unwrap();
        assert!((push.force[1] + 225_000.0 * 0.005 / 0.01875).abs() < 0.5 && low[1].abs() < 1e-7 && (state.factor - 0.005 / 0.01875).abs() < 1e-5);
        assert_eq!(liquid(&p, &mut state, true, [0.0, 0.0, 1.0], Some(&mut low), false, false, &frame, true), None);
        // With infinite fuel it burns what its tanks hold all the same, and
        // pushes by its throttle, tanks empty or not (0x14034A6CB).
        let mut tanks = [1.0, 1.0];
        let push = liquid(&p, &mut state, true, [0.0, 0.0, 0.5], Some(&mut tanks), true, false, &frame, true).unwrap();
        assert!(tanks[0] < 1.0 && (push.force[1] + 225_000.0 * 0.5).abs() < 0.5);
        let mut empty = [0.0, 0.0];
        let push = liquid(&p, &mut state, true, [0.0, 0.0, 0.5], Some(&mut empty), true, false, &frame, true).unwrap();
        assert!((push.force[1] + 225_000.0 * 0.5).abs() < 0.5 && empty == [0.0, 0.0]);
        // Damaged, it burns and pushes nothing. A light vehicle gets 1000
        // m/s2 at most.
        let mut tanks = [1.0, 1.0];
        assert_eq!(liquid(&p, &mut state, true, [0.0, 0.0, 1.0], Some(&mut tanks), false, true, &frame, true), None);
        assert!(tanks[0] < 1.0);
        let push = liquid(&p, &mut state, true, [0.0, 0.0, 1.0], None, true, false, &body(0.0, 100.0), true).unwrap();
        assert!((push.force[1] + 100_000.0).abs() < 0.1);
    }
}
