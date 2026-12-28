//! The old engines (class 5: `engine`, `engine_diesel`, `aircraft_engine`,
//! `turbine`): their tick `sub_14025F950`, read in full
//! (`reference/notes/read_drive_logic.md` 3.9 and its addendum in 3.11;
//! the fluid side in `read_volumes_fluids.md` 7.4). Every constant is a
//! float literal of that function.
//!
//! In the order of the original's tick:
//!
//! * the throttle input bounded to 0..1 (`maxss` / `minss`, 0x14025FAB7 /
//!   0x14025FAC5: no number is 0), cut above the vehicle's `rps_limit`
//!   (x1.25 once damaged, 0x1409AD820), and cut by a misfire of a damaged
//!   engine;
//! * unless the game's `infinite_fuel`: the fuel, air and exhaust gate
//!   ([`burn`]);
//! * the temperature: the engine heats with its speed, trades heat with
//!   its jacket of coolant, drifts toward the air around it (looked at
//!   every 16 ticks, followed over 15), and, with `engine_overheating` and
//!   `vehicle_damage`, an engine hotter than 115 degrees takes a level of
//!   damage at once and then every 300 ticks;
//! * "RPS" and "Temperature" out (the speed the tick began with);
//! * the starter, then the speed law, then the torque slot.
//!
//! Damage is not dealt by anything in this server yet: the two damage
//! numbers the tick reads ([`EngineState::damage`], `a1+960`, and
//! [`EngineState::level`], `a1+8`) start at 0 and only overheating raises
//! the level. Its six fluid connections ([`Pipes`]: fuel, air, two of
//! coolant, two of exhaust; bound by `sub_14025F390`) move fluid between
//! the vehicle's fluid islands (`crate::fluid::net`) and the engine's
//! buffers by `sub_1402015F0`; without infinite fuel and nothing piped to
//! it its buffers stay empty and it does not fire, as the original's.

use super::torque::Slot;
use super::{Electricity, Rules};
use crate::fluid::{self, Volume as Held, NONE};

/// What the starter pulls an engine up to, in turns a second.
const STARTER: f32 = 5.0;
/// Below this an engine does not fire.
const FIRES_FROM: f32 = 2.0;
/// What full throttle adds a tick, per turn a second and one more;
/// a damaged engine's.
const GAIN: f32 = 0.1;
const GAIN_DAMAGED: f32 = 0.06;
/// From this damage level on the engine gives no speed.
const DEAD_LEVEL: u32 = 20;
/// What is left of the speed after a tick.
const KEEP: f32 = 0.99;
/// The rated speed a damaged engine is let run to, times its limit
/// (0x1409AD820).
const DAMAGED_LIMIT: f32 = 1.25;
/// Heat a tick per turn a second.
const HEATING: f32 = 0.0075;
/// How fast the temperature follows the air around it, a tick.
const AMBIENT_DRIFT: f32 = 0.001;
/// Above this, with overheating and damage on, the engine is damaged.
pub const OVERHEATS_AT: f32 = 115.0;
/// Ticks above that per level of damage, and the most levels.
const OVERHEAT_TICKS: u32 = 300;
const MOST_LEVEL: u32 = 50;
/// From this level on it has blown up, once.
const EXPLODES_AT: u32 = 2;
/// Every how many ticks the air around is looked at again (`& 0xF`).
pub const AMBIENT_PERIOD: u32 = 16;
/// The constructor's temperature, ambient value, blend and coolant.
pub const START_TEMPERATURE: f32 = 20.0;
/// The air's linear blend duration and its restart/finish thresholds
/// (`sub_14025E770`, `sub_14025F950`, `sub_140743450`).
const BLEND_TICKS: f32 = 15.0;
const BLEND_NONE: f32 = 0.001;
const BLEND_RESTART: f32 = 0.1;
/// The vehicle XML reader's absent `rps_limit` (0x140262588).
pub const RPS_LIMIT_DEFAULT: f32 = 20.0;
/// Legacy capacity used by `EngineState::new` until its callers migrate
/// to `EngineState::of` with the definition's voxel count.
pub const BUFFER: f32 = 1.0;

/// The fluids by their index (`read_volumes_fluids.md` 7.3).
pub const DIESEL: usize = 1;
pub const CO2: usize = 4;
pub const O2: usize = 10;
pub const FLUIDS: usize = 13;
/// Which fluids are liquids: fresh water, diesel, jet fuel, oil, sea
/// water, slurry, saturated slurry.
const LIQUID: [bool; FLUIDS] = [true, true, true, false, false, true, true, false, true, true, false, false, false];

/// A volume of fluids (`V`, `read_volumes_fluids.md` 7.1): what it can hold
/// and how much of each fluid it holds, in the original's 10-litre units.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Volume {
    pub capacity: f32,
    pub held: [f32; FLUIDS],
}

impl Volume {
    pub const fn empty(capacity: f32) -> Volume {
        Volume { capacity, held: [0.0; FLUIDS] }
    }

    pub fn total(&self) -> f32 {
        self.held.iter().sum()
    }

    /// Its pressure (`sub_1402003B0` / `sub_140200310`): `total * 60 / cap`
    /// for a small one, else `P * 7.5`.
    pub fn pressure(&self) -> f32 {
        let cap = self.capacity;
        if cap <= 8.0 {
            return self.total() * 60.0 / cap;
        }
        let liquid: f32 = (0..FLUIDS).filter(|i| LIQUID[*i]).map(|i| self.held[i]).sum();
        let gas = self.total() - liquid;
        let p = gas * (8.0 / (cap - liquid)).min(1.0) + (liquid * 0.5 * 8.0 / (cap * 60.0)).max(liquid - (cap - 8.0));
        p * 7.5
    }
}

/// The capacity of each of the engine's fuel, air and two exhaust buffers
/// (`comp+1252`, `comp+1176`, `comp+1328`, `comp+1404`) per voxel of its
/// definition (`def+184`): `sub_14025F390`, 0x14025F5ED..0x14025F638.
pub const BUFFER_PER_VOXEL: f32 = 0.004_000_000_2;
/// Its coolant jacket (`comp+1100`): ten units of fresh water in a
/// capacity of ten, at 20 degrees (`sub_14025F390`, 0x14025F5C0..).
pub const COOLANT: f32 = 10.0;
/// The heads its connections pull and push with (`dword_1409AE6A4` -10:
/// fuel and air; `dword_1409ADE9C` +10: the exhausts), and the most the
/// coolant pump's head reaches (`dword_1409ADA98`, 2.0) at 0.1 a turn a
/// second (`dword_1409AD424`).
const PULL: f32 = -10.0;
const PUSH: f32 = 10.0;
const COOLANT_HEAD: f32 = 0.1;
const COOLANT_HEAD_MOST: f32 = 2.0;

/// The engine's fluid connections: the vehicle's fluid slots and islands,
/// and which slot each connection is ([`NONE`] for one it lacks): fuel
/// (`comp+584`, its 1st fluid node), air (`comp+640`, 2nd), coolant in
/// (`comp+808`, 3rd), coolant out (`comp+864`, 4th), exhaust (`comp+696`,
/// 5th), second exhaust (`comp+752`, 6th) - `sub_14025F390`.
pub struct Pipes<'a> {
    pub slots: &'a mut [fluid::Slot],
    pub islands: &'a mut [Held],
    pub at: [u32; 6],
}

impl Pipes<'_> {
    /// No connections at all.
    pub fn none() -> Pipes<'static> {
        Pipes { slots: &mut [], islands: &mut [], at: [NONE; 6] }
    }

    /// `sub_1402015F0(slot, w, head, 1, no_back, no_fwd, -1)` on one
    /// connection, when it is in an island.
    fn exchange(&mut self, which: usize, w: &mut Held, head: f32, no_back: bool, no_fwd: bool) {
        let Some(slot) = self.slots.get_mut(self.at[which] as usize) else { return };
        let Some(island) = self.islands.get_mut(slot.island as usize) else { return };
        fluid::to_volume(slot, island, w, head, 1.0, no_back, no_fwd, fluid::ALL);
    }
}

const FUEL: usize = 0;
const AIR: usize = 1;
const COOLANT_IN: usize = 2;
const COOLANT_OUT: usize = 3;
const EXHAUST: usize = 4;
const EXHAUST_2: usize = 5;

/// An engine as built.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EngineParams {
    /// Its weight in its island: `engine_max_force * max_force_scale /
    /// 2000` - 10 for the `engine`, 30, 50 and 100 for its bigger kin.
    pub weight: f32,
    /// `electric_magnitude`: what the starter draws.
    pub magnitude: f32,
    /// `rps_limit` of the component: above it the throttle is cut.
    pub rps_limit: f32,
    /// `max_force_scale * engine_max_force` (`def+2116`): what its fuel and
    /// air needs go by.
    pub size: f32,
    /// Capacity of each fluid buffer when built through `EngineState::new`.
    pub buffer: f32,
}

impl EngineParams {
    /// `engine_max_force` and `electric_magnitude` are the definition's,
    /// `max_force_scale` and `rps_limit` the vehicle's for the component:
    /// when absent, the XML reader gives 0 and 20 (`sub_140262490`).
    pub fn new(engine_max_force: f32, electric_magnitude: f32, max_force_scale: Option<f32>, rps_limit: Option<f32>) -> EngineParams {
        let scale = max_force_scale.filter(|s| s.is_finite()).unwrap_or(0.0);
        EngineParams {
            weight: engine_max_force * scale / 2000.0,
            magnitude: electric_magnitude,
            rps_limit: rps_limit.filter(|l| l.is_finite()).unwrap_or(RPS_LIMIT_DEFAULT),
            size: scale * engine_max_force,
            buffer: BUFFER,
        }
    }

    /// Legacy constructor input; the fluid binder uses the same voxel count.
    pub fn with_voxels(self, voxels: u32) -> EngineParams {
        EngineParams { buffer: voxels as f32 * BUFFER_PER_VOXEL, ..self }
    }
}

/// An engine as it is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EngineState {
    /// The throttle it burnt at in its last tick (`a1+992`).
    pub throttle: f32,
    /// Turns a second (`a1+996`).
    pub rps: f32,
    /// Degrees (`a1+1040`), and the air last sampled (`a1+1064`). The
    /// blend (`a1+1068`) follows each air change over 15 ticks from its
    /// start (`a1+1080`) by its change (`a1+1084`) and tick (`a1+1072`).
    pub temperature: f32,
    pub ambient: f32,
    pub blend: f32,
    pub blend_start: f32,
    pub blend_change: f32,
    pub blend_tick: f32,
    /// The damage the misfire goes by (`a1+960`) and its damage level
    /// (`a1+8`, at most 50): 0 until damage is dealt.
    pub damage: u32,
    pub level: u32,
    /// Overheat counter (`a1+1096`): damage at zero, then modulo 300.
    pub overheating: u32,
    /// Whether it has blown up (the original makes an explosion of size
    /// `(def+184 / 24)^0.6`; nothing here deals its damage yet).
    pub exploded: bool,
    /// Its coolant boiled over and has not cooled below 200 degrees since
    /// (`comp+1480` of v1.15.33, `modular::boil`).
    pub boiled: bool,
    /// Its fuel, air and two exhaust buffers, and its coolant.
    pub fuel: Held,
    pub air: Held,
    pub exhaust: Held,
    pub exhaust_2: Held,
    pub coolant: Held,
}

impl EngineState {
    /// An engine of `voxels` voxels as bound (`sub_14025F390`).
    pub fn of(voxels: usize) -> EngineState {
        let cap = voxels as f32 * BUFFER_PER_VOXEL;
        let mut coolant = Held::empty(COOLANT);
        coolant.vol[fluid::WATER] = COOLANT;
        coolant.total = COOLANT;
        EngineState {
            throttle: 0.0,
            rps: 0.0,
            temperature: START_TEMPERATURE,
            ambient: START_TEMPERATURE,
            blend: START_TEMPERATURE,
            blend_start: START_TEMPERATURE,
            blend_change: 0.0,
            blend_tick: 0.0,
            damage: 0,
            level: 0,
            overheating: 0,
            exploded: false,
            boiled: false,
            fuel: Held::empty(cap),
            air: Held::empty(cap),
            exhaust: Held::empty(cap),
            exhaust_2: Held::empty(cap),
            coolant,
        }
    }

    /// Build from the legacy engine parameters; all four buffers share
    /// their definition-derived capacity and the jacket starts with water.
    pub fn new(p: &EngineParams) -> EngineState {
        let mut state = EngineState::default();
        state.fuel = Held::empty(p.buffer);
        state.air = Held::empty(p.buffer);
        state.exhaust = Held::empty(p.buffer);
        state.exhaust_2 = Held::empty(p.buffer);
        state
    }
}

impl Default for EngineState {
    /// One of 250 voxels: buffers of one unit.
    fn default() -> EngineState {
        EngineState::of(250)
    }
}

/// Whether a damaged engine misfires this tick: `D != 0 && (D > 300 ||
/// D % (D / 20 + 1) >= 5)`, integer arithmetic.
pub fn misfires(damage: u32) -> bool {
    damage != 0 && (damage > 300 || damage % (damage / 20 + 1) >= 5)
}

/// The engine's efficiency term at a speed (0x14025FADF..0x14025FB08).
pub fn efficiency(rps: f32) -> f32 {
    1.0 / (rps * 0.03 + 0.05) + rps * 0.4 - 6.0
}

/// The bound the original writes as `x > 0 ? (x >= 1 ? 1 : x) : 0`: no
/// number is 0.
fn unit(x: f32) -> f32 {
    if x > 0.0 {
        if x >= 1.0 {
            1.0
        } else {
            x
        }
    } else {
        0.0
    }
}

/// `sub_140200C90(from, to, skip, share)`: the share `share` of every
/// fluid of `from` but `skip` goes to `to`, in index order, as far as the
/// room `to` had at the start goes (not bounded below: an overfull `to`
/// gives back); both totals anew.
pub(crate) fn purge(from: &mut Held, to: &mut Held, skip: usize, share: f32) {
    let mut room = to.cap - to.total;
    for i in (0..FLUIDS).filter(|i| *i != skip) {
        let moved = room.min(share * from.vol[i]);
        room -= moved;
        to.vol[i] += moved;
        from.vol[i] -= moved;
    }
    to.recount();
    from.recount();
}

/// The fuel, air and exhaust gate (the original's branch without
/// `infinite_fuel`, 0x14025FD5D..0x140260BEA): returns the throttle the
/// engine can burn, and moves what it burns - the fuel out of the fuel
/// buffer, the intake's gases to the exhaust (oxygen as CO2) - and its
/// connections fill and empty the buffers.
pub fn burn(p: &EngineParams, state: &mut EngineState, throttle: f32, rps: f32, pipes: &mut Pipes) -> f32 {
    let e = efficiency(rps);
    let fuel_need = ((rps * 0.000_019_999_999) * e) * (p.size / 20000.0);
    let air_need = ((rps * 0.004_999_999_9) * e) * (p.size / 1_200_000.0);
    let fuel_bound = unit(state.fuel.vol[DIESEL] / fuel_need);
    pipes.exchange(FUEL, &mut state.fuel, PULL, false, false);
    let mut t = throttle.min(fuel_bound);
    let flow = unit(air_need / state.air.total);
    let open = unit((state.air.level() - 1.0) - state.exhaust.level());
    let m = flow * open;
    let oxygen = unit((m * state.air.vol[O2]) / (air_need * 0.209_999_99));
    for i in 0..FLUIDS {
        let moved = (state.air.vol[i] * t) * m;
        state.air.vol[i] -= moved;
        state.exhaust.vol[if i == O2 { CO2 } else { i }] += moved;
    }
    state.air.recount();
    t *= oxygen;
    state.fuel.vol[DIESEL] -= t * fuel_need;
    // 0.1 % of every other fluid of the fuel buffer goes to the exhaust.
    purge(&mut state.fuel, &mut state.exhaust, DIESEL, 0.001);
    // The two exhausts even out, fluid by fluid (0x1402605CB..).
    for i in 0..FLUIDS {
        let even = (state.exhaust_2.vol[i] + state.exhaust.vol[i]) * 0.5;
        state.exhaust.vol[i] = even;
        state.exhaust_2.vol[i] = even;
    }
    state.exhaust.recount();
    state.exhaust_2.recount();
    // A damaged engine heats its exhaust toward twelve times its own
    // temperature (0x140260882).
    if state.level != 0 {
        let (k, hot) = (t * 0.1, state.temperature * 12.0);
        state.exhaust.temp += (hot - state.exhaust.temp) * k;
        state.exhaust_2.temp += (hot - state.exhaust_2.temp) * k;
    }
    pipes.exchange(AIR, &mut state.air, PULL, false, false);
    pipes.exchange(EXHAUST, &mut state.exhaust, PUSH, false, false);
    pipes.exchange(EXHAUST_2, &mut state.exhaust_2, PUSH, false, false);
    state.air.recount();
    state.fuel.recount();
    state.exhaust.recount();
    state.exhaust_2.recount();
    t
}

/// The coolant jacket (0x140260C48..0x140260DA7): its two connections,
/// the out side pumped with the engine's speed, and the heat the engine
/// and its coolant trade, by how much of the jacket is liquid.
fn cool(state: &mut EngineState, pipes: &mut Pipes) {
    let head = bounded_head(state.rps.abs() * COOLANT_HEAD);
    pipes.exchange(COOLANT_OUT, &mut state.coolant, head, false, true);
    pipes.exchange(COOLANT_IN, &mut state.coolant, 0.0, true, false);
    let share = if state.coolant.total <= 0.0 { 0.0 } else { state.coolant.liquid() / state.coolant.total };
    let k = unit(share + share) * 0.5;
    let (t, c) = (state.temperature, state.coolant.temp);
    state.temperature = (c - t) * k + t;
    state.coolant.temp = (t - c) * k + c;
}

/// The coolant pump's head: 0 .. 2.
fn bounded_head(x: f32) -> f32 {
    if x > 0.0 {
        if COOLANT_HEAD_MOST > x {
            x
        } else {
            COOLANT_HEAD_MOST
        }
    } else {
        0.0
    }
}

/// One tick of an engine (step B). `axis` is its throttle input
/// (`input_1_axis`), `starter` its on/off input, `ambient` the air's
/// temperature around it when it was looked at this tick, `slot` its
/// torque slot.
#[allow(clippy::too_many_arguments)]
pub fn tick(p: &EngineParams, state: &mut EngineState, axis: f32, starter: bool, ambient: Option<f32>, rules: &Rules, slot: &mut Slot, electricity: &mut impl Electricity, pipes: &mut Pipes) {
    let mut rps = state.rps;
    let limit = if state.level != 0 { p.rps_limit * DAMAGED_LIMIT } else { p.rps_limit };
    let mut throttle = super::bounded(axis, 0.0, 1.0);
    if rps > limit || misfires(state.damage) {
        throttle = 0.0;
    }
    if !rules.infinite_fuel {
        throttle = burn(p, state, throttle, rps, pipes);
    }
    state.throttle = throttle;
    // The original heats at the old speed, exchanges with both coolant
    // ports, blends each newly sampled ambient value, then drifts (0x140260C48..0x140260EE0).
    state.temperature += rps.abs() * HEATING;
    cool(state, pipes);
    if let Some(air) = ambient {
        if air != state.ambient {
            if (air - state.ambient).abs() > BLEND_RESTART {
                state.blend_tick = 0.0;
            }
            state.ambient = air;
            state.blend_start = state.blend;
            state.blend_change = air - state.blend;
        }
    }
    if state.blend_change.abs() <= BLEND_NONE || BLEND_TICKS < state.blend_tick {
        state.blend = state.ambient;
        state.blend_start = state.ambient;
        state.blend_change = state.ambient - state.ambient;
        state.blend_tick = 0.0;
    } else {
        if state.blend_tick != 0.0 {
            state.blend = state.blend_tick * state.blend_change / BLEND_TICKS + state.blend_start;
        }
        state.blend_tick += 1.0;
    }
    state.temperature += (state.blend - state.temperature) * AMBIENT_DRIFT;
    // The level increases on the first hot tick, then every 300 hot ticks.
    if state.temperature > OVERHEATS_AT && rules.engine_overheating && rules.vehicle_damage {
        if state.overheating == 0 {
            state.level = (state.level + 1).min(MOST_LEVEL);
        }
        state.overheating = (state.overheating + 1) % OVERHEAT_TICKS;
    }
    if !state.exploded && rules.engine_overheating && rules.vehicle_damage && state.level >= EXPLODES_AT {
        state.exploded = true;
    }
    if starter {
        let pull = (STARTER - rps).max(0.0);
        let amount = pull.abs() * (p.weight * p.magnitude * 0.1);
        if amount > 0.0 {
            rps += electricity.consume(amount) * pull;
        }
    }
    if rps > FIRES_FROM && state.level < DEAD_LEVEL {
        rps += throttle * if state.level == 0 { GAIN } else { GAIN_DAMAGED } * (rps + 1.0);
    }
    rps *= KEEP;
    state.rps = slot.exchange(p.weight, rps);
}

#[cfg(test)]
mod tests {
    use super::super::{Infinite, Unpowered};
    use super::*;

    const FREE: Rules = Rules { infinite_fuel: true, engine_overheating: true, vehicle_damage: false, space_dlc: false };

    #[test]
    fn an_engine_needs_its_starter_and_runs_to_its_limit() {
        // The game's `engine` as the starter boat has it: weight 10,
        // limited to 8 turns a second.
        let p = EngineParams::new(20000.0, 1.2, Some(1.0), Some(8.0));
        assert_eq!((p.weight, p.rps_limit), (10.0, 8.0));
        let mut slot = Slot::default();
        let mut engine = EngineState::default();
        // Throttle alone does nothing to an engine that stands.
        for _ in 0..100 {
            tick(&p, &mut engine, 1.0, false, None, &FREE, &mut slot, &mut Infinite, &mut Pipes::none());
        }
        assert_eq!(engine.rps, 0.0);
        // The starter turns it over - to 5 at once, on electricity - and
        // from 2 turns a second it fires.
        tick(&p, &mut engine, 0.0, true, None, &FREE, &mut slot, &mut Unpowered, &mut Pipes::none());
        assert_eq!(engine.rps, 0.0);
        tick(&p, &mut engine, 0.0, true, None, &FREE, &mut slot, &mut Infinite, &mut Pipes::none());
        assert!((engine.rps - 5.0 * 0.99).abs() < 1e-5, "{}", engine.rps);
        // Let go of the starter, full throttle: up to its limit, where
        // the throttle is cut and it hunts about the limit.
        let mut most: f32 = 0.0;
        for _ in 0..600 {
            tick(&p, &mut engine, 1.0, false, None, &FREE, &mut slot, &mut Infinite, &mut Pipes::none());
            most = most.max(engine.rps);
        }
        assert!(most > 8.0 && most < 9.0 && engine.rps > 7.0, "{most} {}", engine.rps);
        // No throttle: it runs down by a percent a tick, and below 2
        // turns a second it would not pick up again.
        for _ in 0..200 {
            tick(&p, &mut engine, 0.0, false, None, &FREE, &mut slot, &mut Infinite, &mut Pipes::none());
        }
        assert!(engine.rps < 2.0 && engine.throttle == 0.0, "{}", engine.rps);
        tick(&p, &mut engine, 1.0, false, None, &FREE, &mut slot, &mut Infinite, &mut Pipes::none());
        assert!(engine.rps < 2.0);
        // Absent XML scale and limit read as zero and 20 respectively.
        let bare = EngineParams::new(60000.0, 1.0, None, None);
        assert_eq!((bare.weight, bare.rps_limit, bare.size), (0.0, 20.0, 0.0));
        let scaled = EngineParams::new(60000.0, 1.0, Some(1.0), None).with_voxels(250);
        assert_eq!((scaled.weight, scaled.size, scaled.buffer), (30.0, 60000.0, 250.0 * BUFFER_PER_VOXEL));
        assert_eq!(EngineState::new(&scaled).air.cap, scaled.buffer);
    }

    /// `sub_14025F950` calls the electric draw only for a positive amount.
    #[test]
    fn a_starter_that_draws_nothing_does_nothing() {
        let p = EngineParams::new(20000.0, 0.0, Some(1.0), None);
        let mut engine = EngineState::default();
        tick(&p, &mut engine, 0.0, true, None, &FREE, &mut Slot::default(), &mut Infinite, &mut Pipes::none());
        assert_eq!(engine.rps, 0.0);
    }

    /// The throttle `maxss` / `minss` (0x14025FAB7, 0x14025FAC5): no number
    /// is 0, and the engine keeps a speed that is a number.
    #[test]
    fn a_throttle_that_is_no_number_is_none() {
        let p = EngineParams::new(20000.0, 1.2, Some(1.0), None);
        let mut engine = EngineState { rps: 5.0, ..EngineState::default() };
        tick(&p, &mut engine, f32::NAN, false, None, &FREE, &mut Slot::default(), &mut Infinite, &mut Pipes::none());
        assert_eq!(engine.throttle, 0.0);
        assert!((engine.rps - 5.0 * 0.99).abs() < 1e-6, "{}", engine.rps);
    }

    /// Damage (`sub_14025F950`): the misfire rule, the limit x1.25 and the
    /// smaller gain once damaged, no speed from level 20.
    #[test]
    fn a_damaged_engine_misfires_runs_past_its_limit_and_dies_at_level_20() {
        // 5 % (5 / 20 + 1) = 0; 100 % 6 = 4; 101 % 6 = 5; 301 > 300.
        assert!(!misfires(0) && !misfires(5) && !misfires(100) && misfires(101) && misfires(301));
        let p = EngineParams::new(20000.0, 1.2, Some(1.0), Some(8.0));
        let run = |level: u32, rps: f32| {
            let mut e = EngineState { rps, level, ..EngineState::default() };
            tick(&p, &mut e, 1.0, false, None, &FREE, &mut Slot::default(), &mut Infinite, &mut Pipes::none());
            (e.throttle, e.rps)
        };
        // 9 turns a second: above the limit undamaged, below 8 x 1.25.
        assert_eq!(run(0, 9.0).0, 0.0);
        assert_eq!(run(1, 9.0), (1.0, (9.0 + 0.06 * 10.0) * 0.99));
        assert_eq!(run(0, 5.0).1, (5.0 + 0.1 * 6.0) * 0.99);
        assert_eq!(run(20, 5.0).1, 5.0 * 0.99);
    }

    /// The constructor starts at 20 degrees. Ambient changes are sampled
    /// every 16 ticks and blended for 15; overheating damages immediately,
    /// then every 300 ticks, only when both settings are enabled.
    #[test]
    fn an_engine_heats_with_its_speed_and_overheats_only_with_both_settings() {
        let p = EngineParams::new(20000.0, 1.2, Some(1.0), None);
        let mut e = EngineState { rps: 10.0, ..EngineState::default() };
        assert_eq!((e.temperature, e.coolant.temp, e.coolant.vol[fluid::WATER]), (20.0, 20.0, 10.0));
        tick(&p, &mut e, 0.0, false, None, &FREE, &mut Slot::default(), &mut Infinite, &mut Pipes::none());
        let heated: f32 = 20.0 + 10.0 * HEATING;
        let evened = (20.0 - heated) * 0.5 + heated;
        assert!((e.temperature - (evened + (20.0 - evened) * AMBIENT_DRIFT)).abs() < 1e-6, "{}", e.temperature);
        assert!((e.coolant.temp - ((heated - 20.0) * 0.5 + 20.0)).abs() < 1e-6);
        let mut e = EngineState::default();
        tick(&p, &mut e, 0.0, false, Some(5.0), &FREE, &mut Slot::default(), &mut Infinite, &mut Pipes::none());
        assert_eq!((e.ambient, e.blend, e.blend_tick), (5.0, 20.0, 1.0));
        tick(&p, &mut e, 0.0, false, None, &FREE, &mut Slot::default(), &mut Infinite, &mut Pipes::none());
        assert!((e.blend - 19.0).abs() < 1e-6, "{}", e.blend);
        for _ in 0..14 {
            tick(&p, &mut e, 0.0, false, None, &FREE, &mut Slot::default(), &mut Infinite, &mut Pipes::none());
        }
        assert!((e.blend - 5.0).abs() < 1e-5 && e.blend_tick == 16.0, "{:?}", e);
        tick(&p, &mut e, 0.0, false, None, &FREE, &mut Slot::default(), &mut Infinite, &mut Pipes::none());
        assert_eq!((e.blend, e.blend_change, e.blend_tick), (5.0, 0.0, 0.0));
        let hot = |rules: Rules, ticks: usize| {
            let mut e = EngineState { temperature: 200.0, ambient: 200.0, blend: 200.0, ..EngineState::default() };
            e.coolant.temp = 200.0;
            for _ in 0..ticks {
                tick(&p, &mut e, 0.0, false, None, &rules, &mut Slot::default(), &mut Infinite, &mut Pipes::none());
            }
            (e.level, e.exploded)
        };
        assert_eq!(hot(FREE, 600), (0, false));
        assert_eq!(hot(Rules { vehicle_damage: true, engine_overheating: false, ..FREE }, 600), (0, false));
        let both = Rules { vehicle_damage: true, ..FREE };
        assert_eq!(hot(both, 1), (1, false));
        assert_eq!(hot(both, 300), (1, false));
        assert_eq!(hot(both, 301), (2, true));
    }

    /// The jacket has ten units of water at 20 degrees. Its two heat
    /// exchanges use the post-pipe contents and precede ambient drift.
    #[test]
    fn the_coolant_jacket_takes_half_the_difference_a_tick() {
        let p = EngineParams::new(20000.0, 1.2, Some(1.0), None);
        let mut e = EngineState { temperature: 100.0, ambient: 100.0, blend: 100.0, ..EngineState::of(9) };
        assert_eq!((e.coolant.cap, e.coolant.vol[fluid::WATER], e.coolant.temp), (10.0, 10.0, 20.0));
        assert_eq!(e.fuel.cap, 9.0 * BUFFER_PER_VOXEL);
        assert_eq!(e.exhaust_2.cap, e.fuel.cap);
        tick(&p, &mut e, 0.0, false, None, &FREE, &mut Slot::default(), &mut Infinite, &mut Pipes::none());
        assert_eq!(e.coolant.temp, 60.0);
        assert!((e.temperature - (60.0 + 40.0 * AMBIENT_DRIFT)).abs() < 1e-5, "{}", e.temperature);
        let mut e = EngineState { rps: 10.0, temperature: 100.0, ..EngineState::of(9) };
        tick(&p, &mut e, 0.0, false, None, &FREE, &mut Slot::default(), &mut Infinite, &mut Pipes::none());
        let heated = 100.0 + 10.0 * HEATING;
        let evened = (heated + 20.0) * 0.5;
        assert!((e.coolant.temp - evened).abs() < 1e-4, "{}", e.coolant.temp);
        assert!((e.temperature - (evened + (20.0 - evened) * AMBIENT_DRIFT)).abs() < 1e-4, "{}", e.temperature);
    }

    /// Without infinite fuel an engine with empty buffers burns nothing;
    /// with fuel and air it burns, moves its air to the exhaust (oxygen as
    /// CO2) and draws `T * F` of diesel; with infinite fuel nothing of it
    /// runs and the buffers stay as they are.
    #[test]
    fn without_infinite_fuel_an_engine_burns_what_its_buffers_hold() {
        let p = EngineParams::new(20000.0, 1.2, Some(1.0), None);
        let rules = Rules { infinite_fuel: false, ..FREE };
        let mut dry = EngineState { rps: 10.0, ..EngineState::default() };
        tick(&p, &mut dry, 1.0, false, None, &rules, &mut Slot::default(), &mut Infinite, &mut Pipes::none());
        assert_eq!(dry.throttle, 0.0);
        assert!((dry.rps - 10.0 * 0.99).abs() < 1e-5);
        let mut fed = EngineState { rps: 10.0, ..EngineState::default() };
        fed.fuel.vol[DIESEL] = 0.5;
        fed.air.vol[11] = 0.79;
        fed.air.vol[O2] = 0.21;
        fed.fuel.recount();
        fed.air.recount();
        let before = fed;
        let e = efficiency(10.0);
        let (fuel_need, air_need) = ((10.0 * 0.00002 * e) * (20000.0 / 20000.0), (10.0 * 0.005 * e) * (20000.0 / 1_200_000.0));
        let flow = (air_need / before.air.total).clamp(0.0, 1.0);
        let open = (before.air.level() - 1.0 - before.exhaust.level()).clamp(0.0, 1.0);
        let oxygen = (flow * open * 0.21 / (air_need * 0.21)).clamp(0.0, 1.0);
        tick(&p, &mut fed, 1.0, false, None, &rules, &mut Slot::default(), &mut Infinite, &mut Pipes::none());
        assert!(open > 0.0 && (fed.throttle - oxygen).abs() < 1e-6, "{} {oxygen}", fed.throttle);
        assert!((fed.fuel.vol[DIESEL] - (0.5 - oxygen * fuel_need)).abs() < 1e-6);
        // The oxygen is CO2 in the exhaust, shared by its two halves.
        assert!((fed.exhaust.vol[CO2] - 0.21 * flow * open * 0.5).abs() < 1e-6 && fed.exhaust_2.vol[CO2] == fed.exhaust.vol[CO2] && fed.air.vol[O2] < 0.21);
        let mut free = before;
        tick(&p, &mut free, 1.0, false, None, &FREE, &mut Slot::default(), &mut Infinite, &mut Pipes::none());
        assert_eq!((free.throttle, free.fuel, free.air, free.exhaust), (1.0, before.fuel, before.air, before.exhaust));
    }
}
