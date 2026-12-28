//! Water and gas through an open door or a hole between two compartments,
//! or a compartment and the outside, as v1.15.33 has it (`fluids.md` 4.2;
//! the version rewrote it: older builds had one flow by pressure and one
//! that evened the levels out). Everything is f32 in the original's order
//! of operations.
//!
//! A side of an opening ([`End`]) has a pressure and a level; the pressure
//! under the level grows by [`HEAD`] a metre. The opening is cut at the two
//! levels and wherever the two pressures cross, and through each band
//! flows what the higher side has there, liquid under its level and gas
//! above, by the square root of the difference ([`through`]). What a flow
//! may move in a tick is bounded by what evens out half of the difference,
//! by the room and by what there is. Then the two sides mix a little
//! ([`blend`]).

pub mod older;

use super::{air_pressure, air_temperature, mix, sea_temperature, Volume, CO2, FLUIDS, LIQUID, DIESEL, JET_FUEL, NITROGEN, OIL, OXYGEN, SEA_WATER, TOP};
use crate::logic::sensor::Field;

/// Atmospheres a metre of liquid (`dword_140A07DB4`).
pub const HEAD: f32 = f32::from_bits(0x3CED_5800);
/// What a flow is given of the root of the difference, liquid and gas
/// (0x14027A90B, 0x14027A949), and both times 16.666666.
const LIQUID_FLOW: f32 = 8.54;
const GAS_FLOW: f32 = 15.0;
const PER_TICK: f32 = f32::from_bits(0x4185_5555);
/// Below this difference the root is a straight line (`sub_14027A770`).
const STRAIGHT: f32 = 0.00001;

/// What the exchange keeps of a compartment from tick to tick (`Cv+48` to
/// `Cv+64`), all 0 at first (`sub_1403F4E90`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Pressure {
    /// Its pressure as of the last [`Pressure::settle`] (`+48`), and how
    /// much of it is above that of its gas (`+52`).
    pub now: f32,
    pub over: f32,
    /// The volume that flowed in less that out (`+56`), the sum of the
    /// openings' flow over difference (`+60`) and the largest difference
    /// (`+64`) since.
    pub flow: f32,
    pub ease: f32,
    pub most: f32,
}

/// What `sub_14027A620` works out of a compartment first: whether next to
/// no room for gas is left, that room, and the gas' pressure.
struct Gas {
    cap: f32,
    liquid: f32,
    free: f32,
    room: f32,
    full: bool,
    pressure: f32,
}

impl Gas {
    fn of(v: &Volume) -> Gas {
        let cap = v.cap.max(0.001);
        let liquid = v.liquid();
        let least = 8.0f32.max(cap * 0.05).min(cap * 0.5);
        let free = cap - liquid;
        let room = free.max(least);
        Gas { cap, liquid, free, room, full: least >= free, pressure: (v.gas() * TOP) / room }
    }

    /// The compartment's pressure: its gas' and what is left over of the
    /// last ticks' flows; of one full of liquid at least what it was.
    fn with(&self, kept: &Pressure) -> f32 {
        if self.full {
            self.pressure.max(kept.now)
        } else {
            self.pressure + kept.over
        }
    }
}

impl Pressure {
    /// A tick's new pressure from the flows since the last (the second loop
    /// over the compartments of `sub_1403F0640`): a full compartment's goes
    /// to where its openings' flows would cancel, by half; any other's falls
    /// back to its gas'.
    pub fn settle(&mut self, v: &Volume) {
        let gas = Gas::of(v);
        let now = if gas.full {
            let mut by = 0.0;
            if self.ease > 0.0 {
                by = ((self.flow - (v.cap - v.total).max(0.0) * 0.05) * 0.5) / self.ease;
                if by <= -self.most {
                    by = -self.most;
                }
                if self.most <= by {
                    by = self.most;
                }
            }
            let now = gas.pressure.max(gas.with(self) + by);
            self.over = now - gas.pressure;
            now
        } else {
            self.over *= 0.95;
            self.over + gas.pressure
        };
        *self = Pressure { now, over: self.over, ..Pressure::default() };
    }
}

/// A side of an opening (`sub_14027A620`, 48 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
struct Side {
    /// The pressure at its level and above (`+16`), the level in the world
    /// (`+24`), the room left beside the liquid (`+28`).
    pressure: f32,
    level: f32,
    free: f32,
    /// How much the pressure rises by a unit of gas (`+32`) and of liquid
    /// (`+36`).
    by_gas: f32,
    by_liquid: f32,
    /// No room for gas is left (`+40`).
    full: bool,
}

impl Side {
    /// The pressure at a height.
    fn at(&self, y: f32) -> f32 {
        (self.level - y).max(0.0) * HEAD + self.pressure
    }
}

/// What a tick's exchange did.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Passed {
    /// How much flowed, and the most of a fluid that the mixing replaced.
    pub flowed: f32,
    pub mixed: f32,
    /// The diesel, jet fuel and oil that flowed from the first side to the
    /// second (`sub_14027ABE0`'s last sum, 0x14027ABE0): what counts as oil
    /// on the sea.
    pub oil: f32,
}

/// One side of an opening with its volume: a compartment, or the outside,
/// whose side stays as it was made.
pub struct End<'a> {
    v: &'a mut Volume,
    /// The compartment's kept pressure and the lowest and highest height of
    /// its box (`Cv+36`, `Cv+40`).
    room: Option<(&'a mut Pressure, f32, f32)>,
    side: Side,
}

impl<'a> End<'a> {
    pub fn room(v: &'a mut Volume, kept: &'a mut Pressure, (low, high): (f32, f32)) -> End<'a> {
        let mut end = End { v, room: Some((kept, low, high)), side: Side::default() };
        end.look();
        end
    }

    /// Its side anew from what it holds (`sub_14027A620`).
    fn look(&mut self) {
        let Some((kept, low, high)) = &self.room else { return };
        let gas = Gas::of(self.v);
        let tall = 0.01f32.max(high - low);
        self.side = Side {
            pressure: gas.with(kept),
            level: 1.0f32.min(gas.liquid / gas.cap) * tall + low,
            free: gas.free.max(0.0),
            by_gas: TOP / gas.room,
            by_liquid: (if gas.full { 0.0 } else { gas.pressure / gas.room }) + (tall * HEAD) / gas.cap,
            full: gas.full,
        };
    }

    /// The liquid (`liquid`) or the gas in it.
    fn holds(&self, liquid: bool) -> f32 {
        if liquid { self.v.liquid() } else { self.v.gas() }
    }
}

/// The sea and the air at an opening (`sub_14027B290`): 2000 units of each
/// that reaches it, and a hundred for each of the oil on the sea.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Outside {
    pub v: Volume,
    side: Side,
}

impl Outside {
    /// `at`: the middle of a door, a corner of a hole's box; the opening
    /// from `low` to `high`; the water's height there; the weather's field,
    /// the radiation and the oil on the sea (`sub_1402788F0`).
    pub fn at(at: [f64; 3], low: f32, high: f32, water: f32, field: Field, radiation: f32, spill: f32) -> Outside {
        let middle = (low + high) * 0.5;
        let air = air_pressure(f64::from(middle.max(water)));
        let mut v = Volume::empty(0.0);
        if high > water {
            let x = 1.0f32.min(air) * 2000.0;
            if x > 0.0 {
                v.vol[NITROGEN] = x * 0.7896;
                v.vol[OXYGEN] = x * 0.21;
                v.vol[CO2] = x * 0.0004;
            }
        }
        v.temp = if water > low {
            v.vol[SEA_WATER] = 2000.0;
            v.vol[OIL] = spill * 100.0;
            sea_temperature(field, at[1])
        } else {
            air_temperature(field, at[1])
        };
        v.recount();
        v.cap = 20.0f32.max((v.total * TOP) / 0.000001f32.max(air));
        v.rad = radiation;
        let depth = 0.0f32.max(water - middle);
        let pressure = (((29.0 / (-1.0 - depth * 0.001) + 30.0) - 1.0) + air) - depth * HEAD;
        Outside { v, side: Side { pressure, level: water, ..Side::default() } }
    }

    pub fn end(&mut self) -> End<'_> {
        End { v: &mut self.v, room: None, side: self.side }
    }
}

/// What the bands of an opening let through: the amount, the volume, the
/// roots' sum, and the largest difference of the pressures.
#[derive(Default)]
struct Flow {
    amount: f32,
    volume: f32,
    most: f32,
}

/// `sub_14027A770`.
fn root(x: f32) -> f32 {
    if x < STRAIGHT {
        x / STRAIGHT.sqrt()
    } else {
        x.sqrt()
    }
}

/// One band of an opening `wide` across (`sub_14027A7F0`), positive from
/// `a` to `b`.
fn band(a: &Side, b: &Side, low: f32, high: f32, wide: f32, liquid: bool, flow: &mut Flow) {
    if !(low < high) {
        return;
    }
    let middle = (low + high) * 0.5;
    let difference = a.at(middle) - b.at(middle);
    if difference == 0.0 {
        return;
    }
    let from = if difference > 0.0 { a } else { b };
    if (from.level > middle) != liquid {
        return;
    }
    let sign = if difference <= 0.0 { -1.0 } else { 1.0 };
    let area = (high - low) * wide;
    let (amount, volume) = if liquid {
        let volume = ((area * LIQUID_FLOW) * PER_TICK) * root(difference.abs());
        (volume, volume)
    } else {
        let pressure = from.at(middle);
        let volume = ((area * GAS_FLOW) * PER_TICK) * root(difference.abs() / pressure);
        ((pressure * volume) / TOP, volume)
    };
    flow.amount += amount * sign;
    flow.volume += volume * sign;
    flow.most = flow.most.max((a.at(low) - b.at(low)).abs().max((a.at(high) - b.at(high)).abs()));
}

/// A band cut where the pressures cross (`sub_14027AA70`).
fn bands(a: &Side, b: &Side, low: f32, high: f32, wide: f32, liquid: bool, flow: &mut Flow) {
    let (top, bottom) = (a.at(high) - b.at(high), a.at(low) - b.at(low));
    let mut from = low;
    if !(top * bottom >= 0.0) {
        from = ((high - low) * bottom) / (bottom - top) + low;
        band(a, b, low, from, wide, liquid, flow);
    }
    band(a, b, from, high, wide, liquid, flow);
}

/// The liquid or the gas through an opening from `low` to `high` of `area`
/// for a tick (`sub_14027ABE0`).
fn through<'e>(a: &mut End<'e>, b: &mut End<'e>, low: f32, high: f32, area: f32, liquid: bool, passed: &mut Passed) {
    let wide = area / (high - low);
    let first = a.side.level.min(b.side.level).max(low).min(high);
    let second = a.side.level.max(b.side.level).max(low).min(high);
    let mut flow = Flow::default();
    bands(&a.side, &b.side, low, first, wide, liquid, &mut flow);
    bands(&a.side, &b.side, first, second, wide, liquid, &mut flow);
    bands(&a.side, &b.side, second, high, wide, liquid, &mut flow);
    if flow.amount == 0.0 {
        return;
    }
    for (end, volume) in [(&mut *a, -flow.volume), (&mut *b, flow.volume)] {
        if let Some((kept, ..)) = &mut end.room {
            kept.flow += volume;
            kept.ease += volume.abs() / flow.most.max(0.000001);
            kept.most = kept.most.max(flow.most);
        }
    }
    let (from, to, sign) = if flow.amount <= 0.0 { (b, a, -1.0) } else { (a, b, 1.0) };
    let by = if liquid { to.side.by_liquid + from.side.by_liquid } else { to.side.by_gas + from.side.by_gas };
    let mut amount = flow.amount.abs();
    if by > 0.0 {
        amount = amount.min((flow.most * 0.5) / by);
    }
    if to.room.is_some() {
        amount = amount.min((to.v.cap - to.v.total).max(0.0));
        if liquid && !to.side.full {
            amount = amount.min(to.side.free * 0.25);
        }
    }
    let held = from.holds(liquid);
    amount = amount.min(held);
    if !(amount > 0.0) {
        return;
    }
    let mut oil = 0.0;
    for i in (0..FLUIDS).filter(|i| LIQUID[*i] == liquid) {
        let has = from.v.vol[i];
        let part = ((has * amount) / held).max(0.0).min(has);
        from.v.vol[i] = has - part;
        to.v.vol[i] += part;
        if matches!(i, DIESEL | JET_FUEL | OIL) {
            oil += part;
        }
    }
    from.v.recount();
    to.v.recount();
    let share = 1.0f32.min(amount / to.v.cap);
    to.v.temp += (from.v.temp - to.v.temp) * share;
    to.v.rad += (from.v.rad - to.v.rad) * share;
    from.look();
    to.look();
    passed.flowed += amount;
    passed.oil += oil * sign;
}

/// The two sides of an opening mix (`sub_14027B110`): their gases by the
/// share of the opening above both levels, their liquids by that under
/// both. Returns the most that this replaced of a fluid.
fn blend(a: &mut End, b: &mut End, low: f32, high: f32, area: f32) -> f32 {
    let under = |level: f32| {
        let x = (level - low) / (high - low);
        if x > 0.0 {
            if x >= 1.0 { 1.0 } else { x }
        } else {
            0.0
        }
    };
    let (ua, ub) = (under(a.side.level), under(b.side.level));
    let gases = mix((1.0 - ua).min(1.0 - ub) * area, a.v, b.v, GASES);
    gases.max(mix(ua.min(ub) * area, a.v, b.v, LIQUIDS))
}

/// The fluids as masks of [`mix`].
const LIQUIDS: u32 = mask(true);
const GASES: u32 = mask(false);

const fn mask(liquid: bool) -> u32 {
    let (mut bits, mut i) = (0, 0);
    while i < FLUIDS {
        if LIQUID[i] == liquid {
            bits |= 1 << i;
        }
        i += 1;
    }
    bits
}

/// A tick's exchange through an opening: the liquid, the gas, then the
/// mixing, `area` for the flows and `mixing` for that.
pub fn exchange<'e>(a: &mut End<'e>, b: &mut End<'e>, low: f32, high: f32, area: f32, mixing: f32) -> Passed {
    let mut passed = Passed::default();
    if area > 0.0 && low < high {
        through(a, b, low, high, area, true, &mut passed);
        through(a, b, low, high, area, false, &mut passed);
    }
    passed.mixed = blend(a, b, low, high, mixing);
    passed
}

/// An open door's two areas (0x1403F0640): `side_dist` and `up_dist` are
/// the cells of its opening less one, so that one a cell wide lets nothing
/// through - the original's way.
pub fn door_areas(side_dist: i32, up_dist: i32) -> [f32; 2] {
    let (side, up) = (side_dist as f32, up_dist as f32);
    [(side * 0.0078125) * up, ((side * 15.625) * up) / TOP]
}

/// The area of a hole a damaged voxel, and its mixing (`sub_140401C40`).
pub const HOLE_AREA: f32 = 0.00025;
pub const HOLE_MIXING: f32 = 0.1;
