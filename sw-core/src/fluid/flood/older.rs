//! The exchange through an open door as v1.15.26 and 27 had it
//! (`sub_14039C300`, its loop over the doors): one flow by the difference
//! of the pressures, then one of the liquid that evens the levels out, then
//! the mixing. v1.15.33 lets several times as much through a large door.
//! Nothing but the comparison with recordings of those versions goes by it
//! ([`crate::logic::Logic::flood_as_before`]).

use super::{air_pressure, End, Passed, GASES, LIQUIDS};
use crate::fluid::{mix, Volume, CO2, FLUIDS, LIQUID, NITROGEN, OIL, OXYGEN, SEA_WATER, TOP};

/// A volume's pressure (`sub_140200310`, times 60 and an eighth).
fn pressure(v: &Volume) -> f32 {
    if v.cap <= 8.0 {
        return (v.total * TOP) / v.cap;
    }
    let (liquid, gas) = (v.liquid(), v.gas());
    let gas = gas * 1.0f32.min(8.0 / (v.cap - liquid));
    (gas + (((liquid * 0.5) * 8.0) / (v.cap * TOP)).max(liquid - (v.cap - 8.0))) * TOP * 0.125
}

/// One side: its volume, its pressure, the share of the opening its liquid
/// stands before, and by how many its flow is divided: a compartment's
/// openings (`Cv+44`).
struct Side<'a> {
    v: &'a mut Volume,
    pressure: f32,
    under: f32,
    openings: f32,
}

impl<'a> Side<'a> {
    fn of(end: &'a mut End, low: f32, high: f32, openings: f32) -> Side<'a> {
        let under = |level: f32| ((level - low) / (high - low)).max(0.0).min(1.0);
        let v = &mut *end.v;
        if let Some((_, floor, top)) = &end.room {
            let share = if v.total > 0.0 { v.liquid() / v.cap } else { 0.0 };
            return Side { pressure: pressure(v), under: under((top - floor) * share + floor), v, openings: openings.max(1.0) };
        }
        // The outside: 2000 units of what reaches the opening.
        let (water, middle, under) = (end.side.level, (low + high) * 0.5, under(end.side.level));
        let pressure = if under <= 0.0 { air_pressure(f64::from(middle)) } else { 29.0 / (-1.0 - 0.0f32.max(water - middle) * 0.001) + 30.0 };
        let gas = (1.0f32.min(pressure) * 2000.0) * (1.0 - under);
        let oil = v.vol[OIL] * under;
        v.vol = [0.0; FLUIDS];
        (v.vol[NITROGEN], v.vol[OXYGEN], v.vol[CO2]) = (gas * 0.7896, gas * 0.21, gas * 0.0004);
        (v.vol[SEA_WATER], v.vol[OIL]) = (under * 2000.0, oil);
        v.recount();
        v.cap = 20.0f32.max((v.total * TOP) / 0.000001f32.max(pressure));
        Side { v, pressure, under, openings: 1.0 }
    }

    /// The most the flow by pressure moves for this side.
    fn bound(&self, liquid: f32, difference: f32, half: f32) -> f32 {
        let room = ((self.v.cap - 8.0 - liquid) / half).max(0.001).min(1.0);
        (difference / TOP * self.v.cap).min(room * half) / self.openings
    }

    /// The room left but for the last 8 units.
    fn free(&self) -> f32 {
        (self.v.cap - 8.0) - self.v.total
    }
}

/// Moves a part of a fluid that is there.
fn give(from: &mut Volume, to: &mut Volume, fluid: usize, part: f32) {
    let has = from.vol[fluid];
    let part = part.max(0.0).min(has);
    from.vol[fluid] = has - part;
    to.vol[fluid] += part;
}

/// `area`: `(side * 15.625) * up / 60`.
pub fn exchange(a: &mut End, b: &mut End, low: f32, high: f32, area: f32, openings: [f32; 2]) -> Passed {
    let mut passed = Passed::default();
    let (a, b) = (Side::of(a, low, high, openings[0]), Side::of(b, low, high, openings[1]));
    let difference = (a.pressure - b.pressure).max(-1.0).min(1.0);
    let (mut from, mut to) = if difference >= 0.0 { (a, b) } else { (b, a) };
    let difference = difference.abs();
    let half = (difference * area) * 0.5;
    let liquid = if from.under == 0.0 { 0.0 } else { from.v.liquid() };
    let gas = if from.under == 1.0 { 0.0 } else { from.v.gas() };
    if from.v.total > 0.0 && difference > 0.0 {
        let most = from.bound(liquid, difference, half).min(to.bound(to.v.liquid(), difference, half));
        let amount = most.min(to.v.cap - to.v.total).min(gas + liquid).min(half);
        if amount > 0.0 {
            for fluid in 0..FLUIDS {
                let (share, of) = if LIQUID[fluid] { (from.under, liquid) } else { (1.0 - from.under, gas) };
                if of > 0.0 {
                    let part = ((share * amount) * from.v.vol[fluid]) / of;
                    give(from.v, to.v, fluid, part);
                }
            }
            from.v.recount();
            to.v.recount();
            let share = amount / to.v.cap;
            to.v.temp += (from.v.temp - to.v.temp) * share;
            to.v.rad += (from.v.rad - to.v.rad) * share;
            passed.flowed += amount;
        }
    }
    // The levels: from where the liquid covers more of the opening, a part
    // of each by its share of everything there.
    if to.under - from.under > 0.0 {
        std::mem::swap(&mut from, &mut to);
    }
    let even = (1.0 - difference * 10.0).max(0.0).min(1.0);
    if even > 0.0 {
        let (left, room, liquid) = (from.free(), to.free(), from.v.liquid());
        let least = |free: f32, of: f32| ((free * 0.04) / TOP).min((free * 0.125).max(0.0).min(1.0) * of);
        let amount = (((from.under - to.under) * area) * even).min(liquid).min(room).min(least(room, room)).min(least(left, liquid)).max(0.0);
        let all = from.v.total;
        if all > 0.0 {
            for fluid in (0..FLUIDS).filter(|i| LIQUID[*i]) {
                let part = (amount * from.v.vol[fluid]) / all;
                give(from.v, to.v, fluid, part);
            }
        }
        from.v.recount();
        to.v.recount();
        if to.v.total > 0.0 {
            let share = amount / to.v.total;
            to.v.temp += (from.v.temp - to.v.temp) * share;
            to.v.rad += (from.v.rad - to.v.rad) * share;
        }
        passed.flowed += amount;
    }
    let mixing = (1.0 - (difference * 0.1) / area).max(0.0).min(1.0) * area;
    if mixing > 0.0 {
        let gases = mix((1.0 - from.under) * mixing, from.v, to.v, GASES);
        passed.mixed = gases.max(mix(to.under * mixing, from.v, to.v, LIQUIDS));
    }
    passed
}

#[cfg(test)]
mod tests {
    use super::super::{Outside, Pressure};
    use super::*;
    use crate::logic::sensor::Field;

    /// A room of 1000 units with air in it, the water at the middle of its
    /// door: no difference of pressure, and the levels move a 1500th of the
    /// room that is left, half of it water as the opening is. Today's rule
    /// lets in many times that.
    #[test]
    fn a_door_of_older_versions_evens_the_levels_out_slowly() {
        let through = |older: bool| {
            let mut v = Volume::empty(1000.0);
            v.vol[NITROGEN] = 1000.0 / TOP;
            v.recount();
            let mut kept = Pressure::default();
            let mut outside = Outside::at([0.0; 3], -1.0, 1.0, 0.0, Field::default(), 0.0, 0.0);
            let mut room = End::room(&mut v, &mut kept, (-1.0, 9.0));
            if older {
                exchange(&mut room, &mut outside.end(), -1.0, 1.0, 100.0, [1.0; 2]);
            } else {
                super::super::exchange(&mut room, &mut outside.end(), -1.0, 1.0, 3.0, 100.0);
            }
            v.liquid()
        };
        let (older, today) = (through(true), through(false));
        let free = 1000.0 - 8.0 - 1000.0 / TOP;
        assert!((older - free * 0.04 / TOP * 0.5).abs() < 0.001, "{older}");
        assert!(today > 10.0 * older, "{today} {older}");
    }
}
