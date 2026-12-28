//! Fluids in vehicles: what tanks, pipes and the spaces a hull closes in
//! hold, how pumps, valves and ports move it, and what it weighs
//! (`reference/notes/fluids.md`; `power_fluids_engines.md`, part B).
//!
//! Everything here is an amount in the original's unit, **10 litres**
//! (fluids.md 1.1), kept in a [`Volume`]: thirteen fluids, their total, a
//! temperature and a radiation. Pressures are the original's `h(V)`
//! ([`Volume::level`], `sub_1402003B0`), in atmospheres. The helpers that
//! do all moving are here as the original has them, read in full:
//! [`to_volume`] between a fluid island and a volume of a part
//! (`sub_1402015F0`), [`between`] between two islands (`sub_1402027B0`,
//! pumps and valves), [`mix`] (`sub_140202270`), with the island solve
//! [`solve`] (`sub_1403DAC10`, its first loop). The outside a port opens
//! into is [`outside`] (`sub_140227060`), and what a vehicle feels of its
//! contents is [`tank_weight`] (`sub_140200040`) and [`compartment_force`]
//! (`sub_14039C300`). How the parts of a vehicle use them is [`net`].

pub mod flood;
pub mod net;

/// How many fluids there are (fluids.md 1.4): 0 fresh water, 1 diesel,
/// 2 jet fuel, 3 air, 4 CO2 / exhaust, 5 oil, 6 sea water, 7 steam,
/// 8 slurry, 9 saturated slurry, 10 oxygen, 11 nitrogen, 12 hydrogen.
pub const FLUIDS: usize = 13;
pub const WATER: usize = 0;
pub const DIESEL: usize = 1;
pub const JET_FUEL: usize = 2;
pub const AIR: usize = 3;
pub const CO2: usize = 4;
pub const OIL: usize = 5;
pub const SEA_WATER: usize = 6;
pub const STEAM: usize = 7;
pub const SLURRY: usize = 8;
pub const SATURATED_SLURRY: usize = 9;
pub const OXYGEN: usize = 10;
pub const NITROGEN: usize = 11;
pub const HYDROGEN: usize = 12;
/// "No fluid" in a spawner's `fluid_type`.
pub const NO_FLUID: u32 = 13;
/// Every fluid passes (a mask of all bits, `sub_1400CE230(.., -1)`).
pub const ALL: u32 = u32::MAX;
/// Which fluids are liquids (`sub_140200490`; the flow's switch in
/// `sub_1402010E0`); the others are gases (`sub_140200510`).
pub const LIQUID: [bool; FLUIDS] = [true, true, true, false, false, true, true, false, true, true, false, false, false];
/// Air is kept as what it is made of (`sub_1403C85E0`).
const AIR_SPLIT: [(usize, f32); 3] = [(NITROGEN, 0.7896), (OXYGEN, 0.21), (CO2, 0.0004)];
/// The room a volume keeps for gas (`sub_140200310`: 8.0, 0x1409ADE50).
pub(crate) const ROOM: f32 = 8.0;
/// Highest pressure, atmospheres (60.0, 0x1409ADF78).
const TOP: f32 = 60.0;
/// The capacity of a fluid island (`island+8`, 4.0 at creation; nothing
/// read changes it: fluids.md 8.2, point 7).
pub const ISLAND_CAPACITY: f32 = 4.0;
/// One cell of a tank or compartment holds 1.5625 units (15.625 l).
pub const PER_CELL: f32 = 1.5625;
/// `C.water_density`, `C.water_compartment_force_factor`,
/// `C.gas_compartment_force_factor` (game constants 27..29, fluids.md 5.2).
pub const WATER_DENSITY: f32 = 1000.0;
pub const WATER_FACTOR: f32 = 1.0;
pub const GAS_FACTOR: f32 = 1.0;

/// A body of fluid: the original's volume object (`V+8` cap, `V+12`
/// thirteen amounts, `V+64` total, `V+68` temperature, `V+72` radiation).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Volume {
    pub cap: f32,
    pub vol: [f32; FLUIDS],
    pub total: f32,
    pub temp: f32,
    pub rad: f32,
}

impl Default for Volume {
    fn default() -> Volume {
        Volume::empty(0.0)
    }
}

/// `fminf(fmaxf(x, low), high)`: a value that is no number comes out as
/// `low`, as the original's bounds have it.
pub fn bounded(x: f32, low: f32, high: f32) -> f32 {
    x.max(low).min(high)
}

/// The original's open bound to 0..1 of an opening (`if a > 0 { if a >= 1
/// {1} else {a} } else {0}`): no number is 0.
fn opening_of(a: f32) -> f32 {
    if a > 0.0 {
        if a >= 1.0 { 1.0 } else { a }
    } else {
        0.0
    }
}

/// The target of a transfer: within 20 of `around`, then 0..60, as the
/// original's chain of compares has it.
fn target(x: f32, around: f32) -> f32 {
    let mut t = x;
    if t <= around - 20.0 {
        t = around - 20.0;
    }
    if around + 20.0 <= t {
        t = around + 20.0;
    }
    if t > 0.0 {
        if t >= TOP { TOP } else { t }
    } else {
        0.0
    }
}

impl Volume {
    /// Empty, at 20 degrees, as every volume is made.
    pub const fn empty(cap: f32) -> Volume {
        Volume { cap, vol: [0.0; FLUIDS], total: 0.0, temp: 20.0, rad: 0.0 }
    }

    /// The liquids in it (`sub_140200490`).
    pub fn liquid(&self) -> f32 {
        if self.total <= 0.0 {
            return 0.0;
        }
        (0..FLUIDS).filter(|i| LIQUID[*i]).fold(0.0, |sum, i| sum + self.vol[i])
    }

    /// The gases in it (`sub_140200510`).
    pub fn gas(&self) -> f32 {
        if self.total <= 0.0 {
            return 0.0;
        }
        (0..FLUIDS).filter(|i| !LIQUID[*i]).fold(0.0, |sum, i| sum + self.vol[i])
    }

    /// The total anew from the amounts, in the original's order.
    pub fn recount(&mut self) {
        self.total = self.vol.iter().fold(0.0, |sum, v| sum + v);
    }

    /// One volume's per-tick chemistry (`sub_140200120`): convert the
    /// placeholder air to its three gases, then turn jet fuel plus diesel
    /// into oil at low temperature or reverse that above 300 degrees.
    pub fn react(&mut self) {
        split_air(self);
        if self.temp <= 300.0 {
            if self.vol[2] >= 0.009_999_999_8 && self.vol[1] >= 0.009_999_999_8 {
                self.vol[5] += 0.02;
                self.vol[2] -= 0.009_999_999_8;
                self.vol[1] -= 0.009_999_999_8;
            }
        } else if self.vol[5] >= 0.02 {
            self.vol[5] -= 0.02;
            self.vol[2] += 0.009_999_999_8;
            self.vol[1] += 0.009_999_999_8;
        }
    }

    /// `P(V)` (`sub_140200310`): the amount that pushes, on a 0..8 scale
    /// for a volume larger than 8 units.
    pub fn push(&self) -> f32 {
        if self.cap <= ROOM {
            return self.total;
        }
        let (liquid, gas) = (self.liquid(), self.gas());
        gas * (ROOM / (self.cap - liquid)).min(1.0) + ((liquid * 0.5 * ROOM) / (self.cap * TOP)).max(liquid - (self.cap - ROOM))
    }

    /// `h(V)` (`sub_1402003B0`): the pressure in atmospheres.
    pub fn level(&self) -> f32 {
        if self.cap > ROOM {
            self.push() * TOP * 0.125
        } else {
            self.total * TOP / self.cap
        }
    }

    /// Adds an amount of a fluid; air goes in as what it is made of.
    pub fn add(&mut self, fluid: usize, amount: f32) {
        if fluid == AIR {
            for (part, share) in AIR_SPLIT {
                self.vol[part] += amount * share;
                self.total += amount * share;
            }
        } else if fluid < FLUIDS {
            self.vol[fluid] += amount;
            self.total += amount;
        }
    }

    /// From the 64 bytes of a vehicle's state: total, temperature,
    /// radiation, the thirteen amounts. The capacity is not in it.
    pub fn read(&mut self, record: &[u8]) {
        let f = |at: usize| record.get(at..at + 4).map_or(0.0, |b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]));
        self.total = f(0);
        self.temp = f(4);
        self.rad = f(8);
        for (i, v) in self.vol.iter_mut().enumerate() {
            *v = f(12 + 4 * i);
        }
    }

    /// Into the 64 bytes of a vehicle's state.
    pub fn write(&self, record: &mut [u8]) {
        if record.len() < 64 {
            return;
        }
        let mut put = |at: usize, value: f32| record[at..at + 4].copy_from_slice(&value.to_le_bytes());
        put(0, self.total);
        put(4, self.temp);
        put(8, self.rad);
        for (i, v) in self.vol.iter().enumerate() {
            put(12 + 4 * i, *v);
        }
    }
}

/// A fluid connection of a part (56 bytes in the original): its island
/// (`+32`), what it asks of it this tick (`+40`, positive: out of the
/// island; serialized `demand`), what the last solve granted (`+44`,
/// serialized `flow`), and what went through it in the last move, in
/// litres (`+52`, `sub_1402010E0`: gases at one atmosphere).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Slot {
    pub island: u32,
    pub request: f32,
    pub granted: f32,
    pub flow: f32,
}

/// No island.
pub const NONE: u32 = u32::MAX;

impl Default for Slot {
    fn default() -> Slot {
        Slot { island: NONE, request: 0.0, granted: 0.0, flow: 0.0 }
    }
}

/// Litres that a move carried (`sub_1402010E0`): ten per unit of liquid,
/// ten per unit of gas times sixty, in the order of the fluids; times
/// `sign` (1 for the first slot of a pair, -1 for the second).
pub fn litres(moved: &Volume, sign: f32) -> f32 {
    let mut sum = 0.0f32;
    for i in 0..FLUIDS {
        let v = if LIQUID[i] { moved.vol[i] } else { moved.vol[i] * 60.0 };
        sum = sum + v * 10.0;
    }
    sum * sign
}

/// Step A of the vehicle tick for the fluids (`sub_1403DAC10`, its first
/// loop): each slot is granted of last tick's request `d^2 / sum`, scaled
/// to what its island holds or has room for, and the requests are
/// cleared. `sums` is room for two numbers an island, kept by the caller.
pub fn solve(islands: &[Volume], slots: &mut [Slot], sums: &mut Vec<[f32; 2]>) {
    sums.clear();
    sums.resize(islands.len(), [0.0; 2]);
    for slot in slots.iter() {
        if let Some(sum) = sums.get_mut(slot.island as usize) {
            let d = slot.request;
            if d <= 0.0 {
                sum[1] -= d;
            } else {
                sum[0] += d;
            }
        }
    }
    for slot in slots.iter_mut() {
        let Some(&[out, into]) = sums.get(slot.island as usize) else { continue };
        let island = &islands[slot.island as usize];
        let room = island.cap - island.total;
        let s_in = if into > 0.0 && into > room { room / into } else { 1.0 };
        let s_out = if out > 0.0 && out > island.total { island.total / out } else { 1.0 };
        let d = slot.request;
        let g = if d >= 0.0 {
            if d <= 0.0 { 0.0 } else { (d / out) * d * s_out }
        } else {
            (d / -into) * d * s_in
        };
        slot.granted = g;
        slot.request = 0.0;
    }
}

/// Moves the share `part` of every fluid of `mask` from `from` into `to`,
/// each amount kept at 0 or more, into the record `moved` (the original's
/// loops of `sub_1402015F0` and `sub_1402027B0`); `sign` -1 records the
/// amounts as negative, as the moves back do. The totals anew.
fn carry(from: &mut Volume, to: &mut Volume, part: f32, mask: u32, moved: &mut Volume, sign: f32) {
    for i in 0..FLUIDS {
        if mask >> i & 1 != 0 {
            let m = if sign < 0.0 { -from.vol[i] * part } else { part * from.vol[i] };
            moved.vol[i] = m;
            from.vol[i] = (from.vol[i] - sign * m).max(0.0);
            to.vol[i] = (to.vol[i] + sign * m).max(0.0);
        }
    }
    from.recount();
    to.recount();
    moved.recount();
}

/// `sub_140202270(a, x, y, mask)`: the two volumes trade the share `a`
/// (at most what either holds of `mask`) of their compositions, half each
/// way; temperatures and radiations draw together by `a / cap`. The
/// totals are kept as they were. Returns the most that either has more or
/// less of a fluid than before.
pub fn mix(a: f32, x: &mut Volume, y: &mut Volume, mask: u32) -> f32 {
    let (mut sx, mut sy) = (0.0f32, 0.0f32);
    for i in 0..FLUIDS {
        if mask >> i & 1 != 0 {
            sx = sx + x.vol[i];
            sy = sy + y.vol[i];
        }
    }
    if !(sx > 0.0001 && sy > 0.0001) {
        return 0.0;
    }
    let mut most = 0.0f32;
    let m = a.min(sx.min(sy));
    for i in 0..FLUIDS {
        if mask >> i & 1 != 0 {
            let dy = (m * y.vol[i]) / sy;
            let dx = (x.vol[i] * m) / sx;
            x.vol[i] -= dx;
            y.vol[i] -= dy;
            let even = (dy + dx) * 0.5;
            x.vol[i] = even + x.vol[i];
            y.vol[i] = even + y.vol[i];
            most = most.max((dy - dx).abs() * 0.5);
        }
    }
    let kx = m / x.cap;
    x.temp = (y.temp - x.temp) * kx + x.temp;
    x.rad = (y.rad - x.rad) * kx + x.rad;
    let ky = m / y.cap;
    y.temp = (x.temp - y.temp) * ky + y.temp;
    y.rad = (x.rad - y.rad) * ky + y.rad;
    most
}

/// `sub_1402015F0(slot, W, head, opening, no_back, no_fwd, mask, rec)`:
/// the island of `slot` and a volume `w` of the part (a tank's contents,
/// a compartment, the sea or the air at a port). The request is what
/// brings the island to the capacity-weighted mean of the two pressures
/// (plus `head`, within 20 of the island's, 0..60); the move is last
/// tick's grant, at most half the request times `opening`. `no_back`:
/// nothing comes out of `w`; `no_fwd`: nothing goes into it. Without
/// either the two then mix a little (`sub_140202270`). Returns the record
/// of what moved (negative amounts: out of `w`); the slot's flow is its
/// litres. A slot without an island does nothing.
#[allow(clippy::too_many_arguments)]
pub fn to_volume(slot: &mut Slot, island: &mut Volume, w: &mut Volume, head: f32, opening: f32, no_back: bool, no_fwd: bool, mask: u32) -> Volume {
    let mut rec = Volume::empty(0.0);
    to_volume_noted(slot, island, w, head, opening, no_back, no_fwd, mask, &mut rec);
    rec
}

/// [`to_volume`] with a record that may hold something already, as one of a
/// mod's part does (v1.15.33 `sub_140254750`): the original does not empty
/// it first. The amounts of the fluids not in `mask` stay and count in its
/// total - so in what `w` or the island take of the warmth, and in the
/// slot's flow - and when nothing moves all of it is taken for what did.
#[allow(clippy::too_many_arguments)]
pub fn to_volume_noted(slot: &mut Slot, island: &mut Volume, w: &mut Volume, head: f32, opening: f32, no_back: bool, no_fwd: bool, mask: u32, rec: &mut Volume) {
    let opening = opening_of(opening);
    match granted(slot, island, w, head, opening, no_back, no_fwd) {
        (Some(true), x) => {
            rec.temp = island.temp;
            rec.rad = island.rad;
            let part = x / island.total;
            carry(island, w, part, mask, rec, 1.0);
            let (m, wt) = (rec.total, w.total);
            if m + wt > 0.001 {
                w.temp = ((m * rec.temp) + (wt * w.temp)) / (m + wt);
                w.rad = ((rec.total * rec.rad) + (wt * w.rad)) / (rec.total + wt);
            }
        }
        (Some(false), x) => {
            rec.temp = w.temp;
            rec.rad = w.rad;
            let part = -x / w.total;
            carry(w, island, part, mask, rec, -1.0);
            let whole = island.total - rec.total;
            if whole > 0.001 {
                island.temp = ((island.total * island.temp) - (rec.total * rec.temp)) / whole;
                island.rad = ((island.total * island.rad) - (rec.total * rec.rad)) / (island.total - rec.total);
            }
        }
        (None, _) => {}
    }
    slot.flow = litres(rec, 1.0);
    if !no_back && !no_fwd {
        let a = 1.0 - (rec.total / 0.01).abs();
        if a > 0.0 {
            mix(a.min(1.0) * 0.1 * opening, w, island, mask);
        }
    }
}

/// [`to_volume_noted`] of a mod's script that names the volume itself for
/// the record: each amount is overwritten with what moved before that is
/// added to it. So what flows in stands there twice, in the place of what
/// there was, and what flows out leaves nothing behind.
#[allow(clippy::too_many_arguments)]
pub fn to_volume_noted_in_itself(slot: &mut Slot, island: &mut Volume, w: &mut Volume, head: f32, opening: f32, no_back: bool, no_fwd: bool, mask: u32) {
    let opening = opening_of(opening);
    let (forward, x) = granted(slot, island, w, head, opening, no_back, no_fwd);
    if let Some(forward) = forward {
        if forward {
            (w.temp, w.rad) = (island.temp, island.rad);
        }
        let part = if forward { x / island.total } else { -x / w.total };
        for i in (0..FLUIDS).filter(|i| mask >> i & 1 != 0) {
            let m = if forward { part * island.vol[i] } else { -w.vol[i] * part };
            island.vol[i] = (island.vol[i] - m).max(0.0);
            w.vol[i] = (m + m).max(0.0);
        }
        island.recount();
        w.recount();
        let whole = if forward { w.total + w.total } else { island.total - w.total };
        if whole > 0.001 {
            let even = |of_w: f32, of_island: f32| match forward {
                true => ((w.total * of_w) + (w.total * of_w)) / whole,
                false => ((island.total * of_island) - (w.total * of_w)) / whole,
            };
            let (temp, rad) = (even(w.temp, island.temp), even(w.rad, island.rad));
            let changed = if forward { &mut *w } else { &mut *island };
            (changed.temp, changed.rad) = (temp, rad);
        }
    }
    slot.flow = litres(w, 1.0);
    if !no_back && !no_fwd {
        let a = 1.0 - (w.total / 0.01).abs();
        if a > 0.0 {
            mix(a.min(1.0) * 0.1 * opening, w, island, mask);
        }
    }
}

/// The first half of [`to_volume_noted`]: the slot's request, and what moves
/// now of the last one's grant: into `w` (`true`), out of it, or nothing.
fn granted(slot: &mut Slot, island: &Volume, w: &Volume, head: f32, opening: f32, no_back: bool, no_fwd: bool) -> (Option<bool>, f32) {
    let p_i = island.push();
    let c_i = island.cap.min(ROOM);
    let h_i = island.level();
    let p_w = w.push();
    let c_w = w.cap.min(ROOM);
    let h_w = w.level();
    let mut d = (h_i - h_w) - head;
    let mut request = 0.0;
    if !(no_back && d < 0.0) {
        if no_fwd {
            d = d.min(0.0);
        }
        let mean = ((h_w * c_w) + (h_i * c_i)) / (c_w + c_i);
        if d > 0.0 {
            let t = target(mean + head, h_i);
            let share = if h_i > 0.0 { t / h_i } else { 1.0 };
            request = (1.0 - share) * p_i;
            if c_w - p_w <= request {
                request = c_w - p_w;
            }
        } else if d < 0.0 {
            let t = target(mean - head, h_w);
            let share = if h_w > 0.0 { t / h_w } else { 1.0 };
            request = -(1.0 - share) * p_w;
            let most = -(c_i - p_i);
            if request <= most {
                request = most;
            }
        }
    }
    let mut x = slot.granted;
    slot.request = request;
    slot.granted = 0.0;
    let limit = ((request * opening) * 0.5).abs();
    if x <= -limit {
        x = -limit;
    }
    if limit <= x {
        x = limit;
    }
    let forward = if no_back && x > 0.0 {
        Some(true)
    } else if (no_fwd && x < 0.0) || (!no_back && !no_fwd) {
        Some(x > 0.0)
    } else {
        None
    };
    match forward {
        Some(true) if island.total > 0.0 => {
            if p_i <= x {
                x = p_i;
            }
            if c_w <= x {
                x = c_w;
            }
            (forward, x)
        }
        Some(false) if x < 0.0 && w.total > 0.0 => {
            if x <= -w.total {
                x = -w.total;
            }
            if x <= -1.0 {
                x = -1.0;
            }
            (forward, x)
        }
        _ => (None, x),
    }
}

/// `sub_1402027B0(slot_a, slot_b, head, opening, one_way, mask, rec)`: a
/// pump or valve between the islands of two slots (fluids.md 3.0). A pump
/// of head `H` pushes until `h(b) >= h(a) + H`; a valve (head 0) evens the
/// two out; `one_way` lets nothing flow back, and keeps the two from
/// mixing. Returns the record of what went from `a` to `b` (negative: from
/// `b` to `a`). Nothing happens when either slot has no island or both
/// are on the same one.
#[allow(clippy::too_many_arguments)]
pub fn between(slots: &mut [Slot], islands: &mut [Volume], a: u32, b: u32, head: f32, opening: f32, one_way: bool, mask: u32) -> Volume {
    let mut rec = Volume::empty(0.0);
    between_noted(slots, islands, a, b, head, opening, one_way, mask, &mut rec);
    rec
}

/// [`between`] with a record that may hold something already (v1.15.33
/// `sub_140255910`): see [`to_volume_noted`].
#[allow(clippy::too_many_arguments)]
pub fn between_noted(slots: &mut [Slot], islands: &mut [Volume], a: u32, b: u32, head: f32, opening: f32, one_way: bool, mask: u32, rec: &mut Volume) {
    let (ia, ib) = match (slots.get(a as usize), slots.get(b as usize)) {
        (Some(sa), Some(sb)) => (sa.island, sb.island),
        _ => return,
    };
    if ia == NONE || ib == NONE || ia == ib || ia as usize >= islands.len() || ib as usize >= islands.len() {
        return;
    }
    let (va, vb) = two(islands, ia as usize, ib as usize);
    let (sa, sb) = two(slots, a as usize, b as usize);
    between_volumes_noted(sa, sb, va, vb, head, opening, one_way, mask, rec);
}

/// [`between`] for two slots and their islands wherever they are kept: of
/// two vehicles, when a connection joins their fluids. The caller has
/// checked that both slots have an island and that the two differ.
#[allow(clippy::too_many_arguments)]
pub fn between_volumes(sa: &mut Slot, sb: &mut Slot, va: &mut Volume, vb: &mut Volume, head: f32, opening: f32, one_way: bool, mask: u32) -> Volume {
    let mut rec = Volume::empty(0.0);
    between_volumes_noted(sa, sb, va, vb, head, opening, one_way, mask, &mut rec);
    rec
}

#[allow(clippy::too_many_arguments)]
fn between_volumes_noted(sa: &mut Slot, sb: &mut Slot, va: &mut Volume, vb: &mut Volume, head: f32, opening: f32, one_way: bool, mask: u32, rec: &mut Volume) {
    let p_a = va.push();
    let c_a = va.cap.min(ROOM);
    let h_a = va.level();
    let p_b = vb.push();
    let c_b = vb.cap.min(ROOM);
    let h_b = vb.level();
    let mut d = (h_a - h_b) + head;
    let opening = opening_of(opening);
    if one_way {
        d = d.max(0.0);
    }
    let mean = ((h_b * c_b) + (h_a * c_a)) / (c_b + c_a);
    let mut r = 0.0;
    if d > 0.0 {
        let t = target(mean - head, h_a);
        let share = if h_a > 0.0 { t / h_a } else { 1.0 };
        r = (1.0 - share) * p_a;
        if c_b - p_b <= r {
            r = c_b - p_b;
        }
    } else if d < 0.0 {
        let t = target(mean + head, h_b);
        let share = if h_b > 0.0 { t / h_b } else { 1.0 };
        r = -(1.0 - share) * p_b;
        let most = -(c_a - p_a);
        if r <= most {
            r = most;
        }
    }
    let (ga, gb) = (sa.granted, sb.granted);
    sa.request = r;
    sb.request = -r;
    sa.granted = 0.0;
    sb.granted = 0.0;
    let limit = ((r * opening) * 0.5).abs();
    let mut x = 0.0f32;
    if ga > 0.0 && gb < 0.0 {
        x = ga.min(-gb);
    } else if ga < 0.0 && gb > 0.0 {
        x = ga.max(-gb);
    }
    if x <= -limit {
        x = -limit;
    }
    if limit <= x {
        x = limit;
    }
    if x > 0.0 {
        let total = va.total;
        if total > 0.0 {
            if p_a <= x {
                x = p_a;
            }
            rec.temp = va.temp;
            rec.rad = va.rad;
            carry(va, vb, x / total, mask, rec, 1.0);
            let whole = rec.total + vb.total;
            if whole > 0.001 {
                vb.temp = ((rec.total * rec.temp) + (vb.total * vb.temp)) / whole;
                vb.rad = ((vb.total * vb.rad) + (rec.total * rec.rad)) / (rec.total + vb.total);
            } else {
                vb.temp = rec.temp;
                vb.rad = rec.rad;
            }
        }
    } else if x < 0.0 && !one_way {
        let total = vb.total;
        if total > 0.0 {
            if x <= -p_b {
                x = -p_b;
            }
            rec.temp = vb.temp;
            rec.rad = vb.rad;
            carry(vb, va, -x / total, mask, rec, -1.0);
            let whole = va.total - rec.total;
            if whole > 0.001 {
                va.temp = ((va.total * va.temp) - (rec.total * rec.temp)) / whole;
                va.rad = ((va.total * va.rad) - (rec.total * rec.rad)) / (va.total - rec.total);
            } else {
                va.temp = rec.temp;
                va.rad = rec.rad;
            }
        }
    }
    sa.flow = litres(rec, 1.0);
    sb.flow = litres(rec, -1.0);
    if !one_way {
        let m = 1.0 - (rec.total / 0.01).abs();
        if m > 0.0 {
            mix(m.min(1.0) * 0.1 * opening, va, vb, mask);
        }
    }
}

/// Two different elements of a slice, both to change.
fn two<T>(items: &mut [T], a: usize, b: usize) -> (&mut T, &mut T) {
    if a < b {
        let (low, high) = items.split_at_mut(b);
        (&mut low[a], &mut high[0])
    } else {
        let (low, high) = items.split_at_mut(a);
        (&mut high[0], &mut low[b])
    }
}

/// The `powf` base of the original air-pressure function
/// (`sub_1401CE060`): height and the scaled product are each rounded to
/// f32 before the subtraction is rounded for `powf`.
fn air_pressure_base(y: f64) -> f32 {
    let height = y as f32;
    let narrowed = (f64::from(height) - 0.0) as f32;
    let scaled = (f64::from(narrowed) * 0.000_022_413_793_f64) as f32;
    (1.0_f64 - f64::from(scaled)) as f32
}

/// The pressure of the air at a height, atmospheres (`sub_1401CE060`,
/// used by `sub_140227060`). The direct greater-than test lets NaN reach
/// `powf`, as in the original.
pub fn air_pressure(y: f64) -> f32 {
    if y > 40_000.0 {
        return 0.0;
    }
    air_pressure_base(y).powf(5.359_502_3_f32)
}

/// The pressure of the sea `depth` metres down, atmospheres: 1 at the
/// surface, 1.029 a metre down, 1.28 at ten (`sub_140227060`).
pub fn sea_pressure(depth: f64) -> f32 {
    30.0 + 29.0 / (-1.0 - 0.001 * depth.max(0.0) as f32)
}

/// The CO2 of the outside air of a port (`sub_140227060`).
pub const OUTSIDE_CO2: f32 = f32::from_bits(0x3C03_126E);

/// The air a port opens into at height `y` (fluids.md 3.3): 20 units of
/// air, with a capacity that makes its pressure that of the air there.
pub fn air(y: f64, temp: f32) -> Volume {
    let mut w = Volume::empty(0.0);
    w.vol[NITROGEN] = 15.792;
    w.vol[OXYGEN] = 4.2;
    // dword_1409AD2B0 is 0x3C03126E, 0.0079999994: one f32 step below
    // 0.008 (0x3C03126F), read in the 1.15.27 binary at 0x140227224.
    w.vol[CO2] = OUTSIDE_CO2;
    w.total = 20.0;
    w.temp = temp;
    w.cap = 20.0 * TOP / air_pressure(y);
    w
}

/// The sea a port opens into `depth` metres down: 20 units of sea water
/// and the oil spilt there, at the pressure there.
pub fn sea(depth: f64, temp: f32, spilt: f32) -> Volume {
    let mut w = Volume::empty(0.0);
    w.vol[OIL] = spilt;
    w.vol[SEA_WATER] = 20.0;
    w.total = spilt + 20.0;
    w.temp = temp;
    let p = sea_pressure(depth);
    w.cap = (w.total + ROOM) - ROOM * p / TOP;
    w
}

/// The air's temperature at height `y` in a weather field
/// (`sub_1401D8090(.., 1)`, as a port's outside takes it, 0x140227236).
pub fn air_temperature(field: crate::logic::sensor::Field, y: f64) -> f32 {
    let a = opening_of((field[1] - 0.400_000_01) / 0.600_000_02);
    let s = a * 0.800_000_01 + 0.1 * 0.2;
    let c = s * (s * s);
    let warm = 30.0 - c * 10.0;
    ((((-15.0 - c * 15.0) - warm) * (1.0 - field[0])) + warm - ((y.max(0.0) as f32) / 1000.0) * 6.5).max(-270.0)
}

/// The sea's temperature at height `y` in a weather field
/// (`sub_1401D7FA0`, 0x140227172).
pub fn sea_temperature(field: crate::logic::sensor::Field, y: f64) -> f32 {
    let (w0, w1) = (field[0], field[1]);
    let deep = -(y as f32).min(0.0);
    ((deep / 1000.0) * 3.0) * ((1.0 - w0) - 0.5) + (((1.0 - w1 * 4.0) - (8.0 - w1 * 5.0)) * (1.0 - w0) + (8.0 - w1 * 5.0))
}

/// The original's `c_math_blend_value<float>` with its plain (linear)
/// easing: a value that goes to a target set anew over `duration` ticks
/// (`sub_1406EB6F0` sets, `sub_1406EB740` steps, `sub_140743450` at
/// 0x140743D7C eases).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Blend {
    pub target: f32,
    pub current: f32,
    elapsed: f32,
    duration: f32,
    start: f32,
    delta: f32,
}

impl Blend {
    /// The temperature around a class-24 part (`comp+1664`, the
    /// constructor `sub_140300E10`: 20 degrees, over 15 ticks).
    pub const AROUND: Blend = Blend { target: 20.0, current: 20.0, elapsed: 0.0, duration: 15.0, start: 20.0, delta: 0.0 };
    /// A hull compartment's ambient blend (Cv+248, `sub_1403A1560`):
    /// initially 20 degrees, with a 16 tick linear transition.
    pub const COMPARTMENT: Blend = Blend { target: 20.0, current: 20.0, elapsed: 0.0, duration: 16.0, start: 20.0, delta: 0.0 };
    /// The manual pump handle starts closed and blends over 60 ticks
    /// (sub_140300E10 initializes comp+2360; sub_140302340 case 0x16).
    pub const MANUAL_PUMP: Blend = Blend { target: 0.0, current: 0.0, elapsed: 0.0, duration: 60.0, start: 0.0, delta: 0.0 };

    /// A new target (`sub_1406EB6F0`): a jump of more than 0.1 starts the
    /// count again; the blend goes from where it is.
    pub fn set(&mut self, value: f32) {
        if value != self.target {
            if (value - self.target).abs() > 0.1 {
                self.elapsed = 0.0;
            }
            self.target = value;
            self.start = self.current;
            self.delta = value - self.current;
        }
    }

    /// One tick (`sub_1406EB740`): done when there is next to nothing to
    /// go or the time is past; otherwise `start + elapsed * delta /
    /// duration` from the second tick on.
    pub fn step(&mut self) {
        if self.delta.abs() <= 0.001 || self.duration < self.elapsed {
            self.current = self.target;
            self.start = self.target;
            self.delta = self.target - self.target;
            self.elapsed = 0.0;
        } else {
            if self.elapsed != 0.0 {
                self.current = (self.elapsed * self.delta) / self.duration + self.start;
            }
            self.elapsed += 1.0;
        }
    }

    /// Whether it is at its target with nothing to go.
    pub fn settled(&self) -> bool {
        self.current == self.target && self.delta == 0.0
    }
}

/// The outside of a port at height `y` where the water stands at
/// `water`: the sea under it, the air over it (`sub_140227060`), at the
/// air's or the sea's temperature, with `spilt` oil on the sea.
pub fn outside(y: f64, water: f64, air_temp: f32, sea_temp: f32, spilt: f32) -> Volume {
    if water <= y {
        air(y, air_temp)
    } else {
        sea(water - y, sea_temp, spilt)
    }
}

/// The weight of a tank's contents at height `y` (`sub_140200040`,
/// types 8 and 20): 10 N a unit, liquid and gas alike, fading to nothing
/// at 40 km. Downwards: negative.
pub fn tank_weight(v: &Volume, y: f64) -> f32 {
    let r = (y / 40_000.0) as f32;
    let mut fade = 1.0 - r;
    if fade > 0.0 {
        if fade >= 1.0 {
            fade = 1.0;
        }
    } else {
        fade = 0.0;
    }
    (v.liquid() + v.gas()) * (fade * -10.0)
}

/// `k`, the divisor of buoyancy for a body of this mass
/// (`physics_overview.md` 4.2): 10 to 2 t, 20 from 25 t.
pub fn divisor(mass: f32) -> f32 {
    10.0 + 10.0 * ((mass - 2000.0) / 23000.0).clamp(0.0, 1.0)
}

/// The force of a hull compartment's contents on its body, upwards
/// (fluids.md 5.2): twice `rho g V / k` for the liquid, and for the gas
/// above one atmosphere; `gravity` is the body's, m/s2 (`B+2380`).
pub fn compartment_force(liquid: f32, gas: f32, cap: f32, mass: f32, gravity: f32) -> f32 {
    let k = divisor(mass);
    let f = WATER_DENSITY * WATER_FACTOR * -gravity * liquid * 0.01 / k + WATER_DENSITY * GAS_FACTOR * -gravity * (gas - cap / TOP).max(0.0) * 0.01 / k;
    if f < 0.0 {
        2.0 * f
    } else {
        0.0
    }
}

/// What a tank of capacity `cap` holds at construction (`sub_1403C85E0`,
/// fluids.md 2.2): `cap * fill * 0.99` of its fluid and an atmosphere of
/// air over it; a gas tank of type 8 holds one atmosphere of its gas, one
/// of type 20 sixty. Diesel and jet fuel start empty and are filled, with
/// tile-stock limits, by `Fluids::initialize_air` on the first spawn.
pub fn tank_at_spawn(cap: f32, fluid: u32, fill: f32, compressed: bool, fuel: bool) -> Volume {
    let mut v = Volume::empty(cap);
    let fuel_fluid = fluid == DIESEL as u32 || fluid == JET_FUEL as u32;
    let mut amount = if fuel_fluid && !fuel { 0.0 } else { cap * fill * 0.99 };
    let mut air = cap / TOP;
    if matches!(fluid as usize, AIR | CO2 | STEAM | OXYGEN | NITROGEN | HYDROGEN) {
        air = 0.0;
        if !compressed {
            amount /= TOP;
        }
    }
    if (fluid as usize) < FLUIDS {
        v.vol[fluid as usize] += amount;
        v.total += amount;
    }
    v.vol[AIR] += air;
    v.total += air;
    split_air(&mut v);
    v
}

/// The air of a volume as what it is made of (the end of
/// `sub_1403C85E0`'s cases).
fn split_air(v: &mut Volume) {
    let air = v.vol[AIR];
    if air > 0.0 {
        v.vol[AIR] = 0.0;
        for (part, share) in AIR_SPLIT {
            v.vol[part] += air * share;
        }
    }
}

/// What a `water_spawner` puts into its compartment at the spawn: the
/// share `fill` of it, 0.99 of that, of its fluid (gases at 60 atm), and
/// nothing of diesel, jet fuel or "none". The later class-24 first-spawn
/// pass fills diesel and jet fuel from the tile stock.
pub fn spawn_into(v: &mut Volume, fluid: u32, fill: f32) {
    if fluid == DIESEL as u32 || fluid == JET_FUEL as u32 {
        return;
    }
    let free = v.cap - v.total;
    let amount = free.min(v.cap * fill * 0.99);
    if fluid != NO_FLUID && (fluid as usize) < FLUIDS {
        v.vol[fluid as usize] += amount;
        v.total += amount;
    }
    split_air(v);
}

/// What the first spawn of a vehicle (`sub_1404E45B0`, the class-24
/// branch of its fill over each body's components, read in the 1.15.26
/// decompilation) puts into the compartment of a `water_spawner` of diesel
/// or jet fuel, which the loader passes over ([`spawn_into`]): the share
/// `fill` of the compartment, 0.99 of that, no more than it has room for,
/// and no air. Nothing for any other fluid. Without `infinite_money` on a
/// player's workbench spawn the original takes no more than the tile's
/// store holds and draws the store down; this server has no tile stores
/// and always fills (as for coal and fuel rods, `steam.md` 1.6a).
pub fn spawn_fuel_into(v: &mut Volume, fluid: u32, fill: f32) {
    if fluid != DIESEL as u32 && fluid != JET_FUEL as u32 {
        return;
    }
    let amount = (v.cap - v.total).min(v.cap * fill * 0.990_000_01);
    if amount > 0.0 {
        v.vol[fluid as usize] += amount;
        v.total += amount;
    }
}

#[cfg(test)]
mod tests;
