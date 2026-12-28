//! Jet engines (class 34): a chain of parts that hand each other "air".
//!
//! The original has no engine object (`flight.md`, 5). Each part - intake,
//! compressor, combustion chamber, turbine, exhaust - holds six numbers:
//! a speed in turns a second, air coming in and going out, a temperature
//! coming in and going out, and the speed it had a tick ago. Every tick
//! (step B, `sub_140264760`) a part first evens its air out with its
//! neighbours' - what it gives with what they take, what it takes with
//! what they give - and then does its one thing:
//!
//! * the compressor moves air from its in to its out by its speed, and is
//!   braked by it; a starter turns it slowly;
//! * the chamber adds `1600 * throttle * speed` to the air that passes;
//! * the turbine takes half of the air that reaches it and turns it into
//!   speed;
//! * the exhaust turns all it gets above 1000 into thrust, 32 N for each
//!   unit.
//!
//! Then (step C, `sub_1402689E0`) all parts that are joined, exhausts
//! apart, share their speed: that is the shaft. Nothing checks the order
//! of the parts, **nothing needs air from outside** - an engine without an
//! intake runs - and the temperature is only shown.
//!
//! With the game's "infinite fuel" the chamber needs no fuel line; with
//! real fuel it burns out of a small buffer that the fluid network fills,
//! which is not worked out here: the buffer's level is the caller's.

use std::f32::consts::PI;

use crate::drive::torque::Slot;
use crate::drive::{dot, limited, BodyFrame, Electricity, Mount, Push};
use crate::flight::air::jet_air;
use crate::flight::attributes::{JetFace, JET_CHAMBER, JET_COMPRESSOR, JET_DUCT, JET_EXHAUST, JET_INTAKE, JET_TURBINE};
use crate::space::Wake;

/// The afterburner's factor on an exhaust's thrust, as the original has
/// it - and it looks unintended (`flight.md`, 5.2). With "Afterburner" on
/// (`comp+576`) and anything in the exhaust's buffer (`fminf(total @
/// comp+1016, 0.001) > 0`), each component of the force is multiplied by
/// `((held / 0.001) * 0.5) + 1`, `held` the jet fuel **standing in the
/// exhaust's buffer** (`comp+972`) - which this never burns: the buffer's
/// `sub_140200C90(buffer, sink, 2, 0.001)` just before moves a thousandth
/// of every fluid *but* jet fuel out (0x14026561B; `sub_140200C90` skips
/// its third argument's index, read at 0x140200C90). Read again [D]
/// 0x1402656C1..0x1402656F5. A fuel line keeps 0.067 l or more in there:
/// a factor of 34 and up, so that in practice an afterburner pushes with
/// all the `100 * M` the force's limit lets through. It is kept as read,
/// not mended; what the buffer holds is the fluids'. `None` when it does
/// nothing.
pub fn afterburner(on: bool, total: f32, held: f32) -> Option<f32> {
    // `fminf(total, 0.001) > 0`: no number counts (fminf gives 0.001).
    (on && total.min(AFTERBURNER_UNIT) > 0.0).then(|| held / AFTERBURNER_UNIT * 0.5 + 1.0)
}

/// The litres the afterburner's factor counts in (0x1402656C8).
const AFTERBURNER_UNIT: f32 = 0.001;

/// What a part's fuel buffer holds (`comp+960`, 0.4: `sub_140264270`),
/// the head its connection pulls with (-10), and the share of every fluid
/// but jet fuel an exhaust's buffer loses a tick (`sub_140200C90(.., 2,
/// 0.001)`, 0x14026561B).
pub const FUEL_BUFFER: f32 = 0.4;
pub const FUEL_PULL: f32 = -10.0;
pub const PURGE: f32 = 0.001;

/// What a starter adds each tick, in turns a second (0x1409AD304), for
/// this much electricity (0x1409AD424).
const STARTER: f32 = 0.01;
const STARTER_DRAW: f32 = 0.1;
/// What is left of a compressor's speed after a tick (0x1409AD784).
const COMPRESSOR_KEEP: f32 = 0.99;
/// Air a compressor wants to hold between its in and its out for each
/// turn a second (0x1409ADFA4), how much of the difference it moves in a
/// tick (0x1409AD4B0), and what moving one unit costs it in speed
/// (0x1409AD254).
const COMPRESSION: f32 = 100.0;
const COMPRESSOR_SHARE: f32 = 0.2;
const COMPRESSOR_COST: f32 = 0.0001;
/// Below this speed a chamber does not burn (0x1409AD5DC).
const IGNITION: f32 = 0.5;
/// Air a chamber adds for each turn a second at full throttle
/// (0x1409AE064), the heat it adds, and the litres of jet fuel it burns
/// for it each tick (0x1409AD260).
const COMBUSTION: f32 = 1600.0;
const HEAT: f32 = 0.1;
const FUEL: f32 = 0.0002;
/// Turns a second a turbine gains for each unit of air it takes
/// (0x1409AD250); what it loses of its speed is a ten-thousandth of it
/// for each turn a second (0x1409AE0AC), at most a fiftieth (0x1409AD34C).
const TURBINE_GAIN: f32 = 0.000075;
const TURBINE_LOSS: f32 = 10000.0;
const TURBINE_LOSS_MOST: f32 = 0.02;
/// A turbine's weight in a torque island (the medium turbine's "RPS").
const TURBINE_MASS: f32 = 160.0;
/// The air an exhaust lets by for nothing (0x1409AE054), and newtons for
/// each unit above it (0x1409ADF3C).
const EXHAUST_FREE: f32 = 1000.0;
const EXHAUST_THRUST: f32 = 32.0;
/// The most an exhaust or a fan accelerates its vehicle, in m/s2.
const THRUST_MOST: f32 = 100.0;
/// Ram air for each m/s an intake goes forward (0x1409AD424).
const RAM: f32 = 0.1;
/// A large intake is a fan: above this speed (turns a second) it pushes,
/// with this many newtons for each turn above it (0x1409AE078), and loses
/// a six-hundredth of them a tick.
const FAN_FROM: f32 = 5.0;
const FAN_THRUST: f32 = 2600.0;
/// An intake's blades of more than this length make it a fan (0x1409AD6A4).
const FAN_BLADES: f32 = 0.75;
/// What is left of an intake's speed each tick it is under water
/// (0x1409AD6C0).
const FLOODED_KEEP: f32 = 0.8;
/// An intake under water breaks when it turns faster than this
/// (`sub_1402B8DC0` of v1.15.33, line 1693).
const STRUCK_FROM: f32 = 0.5;
/// A combustion chamber that turns faster than this blows up, with
/// `engine_overheating` and `vehicle_damage` (`sub_1402B8DC0`, line 1515).
pub const CHAMBER_BURSTS: f32 = 200.0;
/// A turning exhaust: how far its nozzle goes in a tick, in radians - 3
/// degrees, `0.052359879` as the original has it (0x140264D7A) - and the
/// electricity that takes.
const NOZZLE_STEP: f32 = 0.052_359_879;
const NOZZLE_DRAW: f32 = 0.01;

/// A part of a jet as built.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PartParams {
    /// `jet_engine_component_type`: intake 0, compressor 1, chamber 2,
    /// turbine 3, exhaust 4.
    pub kind: u32,
    /// How the vehicle has it.
    pub mount: Mount,
    /// An intake with a fan (`jet_engine_intake_large`).
    pub fan: bool,
    /// An exhaust whose nozzle turns (`jet_engine_exhaust_rotating`).
    pub rotating: bool,
    /// `jet_engine_efficiency`: factor of an exhaust's thrust.
    pub efficiency: f32,
    /// `electric_magnitude`: what a turbine generates by.
    pub magnitude: f32,
}

impl PartParams {
    /// `flags`, `drive` and `flight` are the definition's.
    pub fn new(flags: u64, drive: &crate::drive::attributes::Attributes, flight: &crate::flight::attributes::Attributes, mount: &Mount) -> PartParams {
        PartParams {
            kind: flight.jet_engine_component_type,
            mount: *mount,
            fan: drive.force_emitter_blade_physics_length > FAN_BLADES,
            rotating: flags & crate::flight::attributes::FLAG_ROTATING_EXHAUST != 0,
            efficiency: flight.jet_engine_efficiency,
            magnitude: drive.electric_magnitude,
        }
    }
}

/// A part of a jet as it is: what its state has.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Part {
    /// Its own copy of the shaft's speed, in turns a second.
    pub rps: f32,
    /// `rps` as its last tick left it: what the others' sharing reads.
    pub rps_prev: f32,
    pub air_in: f32,
    pub air_out: f32,
    pub temp_in: f32,
    pub temp_out: f32,
    /// An intake's fan angle, or a turning nozzle's, in radians.
    pub prop_rotation: f32,
    /// Its number outputs, as its last tick wrote them: "Air Pressure",
    /// then "Temperature" and "RPS" - for an intake "Air Pressure" and
    /// "RPS".
    pub outputs: [f32; 3],
    /// What a turbine generated in its last tick: for the store of its
    /// electric island.
    pub generated: f32,
    /// An intake: its fan struck the water in its last tick, whole and
    /// turning faster than [`STRUCK_FROM`]. The caller damages what is
    /// joined to it ([`Chain::joined`]).
    pub struck: bool,
}

/// What comes into a part in a tick. Which input is which goes by the
/// part's kind.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PartInput {
    /// Its on/off input: a compressor's "Compressor" (the starter), an
    /// exhaust's "Afterburner".
    pub on: bool,
    /// Its first number input: a chamber's "Throttle", an exhaust's
    /// "Thrust Spoiler".
    pub value: f32,
    /// Its second: a turning exhaust's "Rotation Target".
    pub target: f32,
    pub damaged: bool,
    /// An intake: it sits in a closed compartment of the hull, and does
    /// nothing.
    pub inside: bool,
    /// An intake: it is under water, with the game's vehicle damage on.
    /// (That this also damages every part joined to it is the caller's,
    /// [`Part::struck`].)
    pub flooded: bool,
    /// An intake: the game's `vehicle_damage` (settings+74), under which
    /// the smoke at it slows its fan (0x140267767).
    pub vehicle_damage: bool,
    /// An intake: the value of the world's list of point sources at it
    /// (`sub_140223330(a16, pos)`, the most of `strength / (distance /
    /// radius)` over the list at `a16+720`, 0 to 1); 0 in clear air. The
    /// volcanoes fill that list ([`crate::volcano::Smoke`]).
    pub smoke: f32,
    /// An exhaust: all its buffer holds (`comp+1016`), of which `buffer`
    /// is the jet fuel - the afterburner's condition.
    pub held: f32,
}

/// No shaft: an exhaust.
const NONE: u32 = u32::MAX;

/// The jet parts of one body: which is joined to which, and what each is
/// doing.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Chain {
    pub params: Vec<PartParams>,
    pub parts: Vec<Part>,
    /// For each part where its neighbours are in `joined`: those toward
    /// the intake first (from `.0` up to `.1`), then those toward the
    /// exhaust (up to `.2`).
    spans: Vec<(u32, u32, u32)>,
    joined: Vec<u32>,
    /// Which shaft each part is on.
    shaft: Vec<u32>,
    /// Room for the sharing, a place for each shaft: the speeds' sum and
    /// how many.
    shafts: Vec<(f32, f32)>,
}

impl Chain {
    /// The parts in the order the body has its components, which is the
    /// order they are to be ticked in, and what joins them: `(a, b)` for
    /// a face of `a` toward the exhaust that meets a face of `b` toward
    /// the intake - straight, or through ducts ([`links`]). Ducts are no
    /// parts.
    pub fn new(params: Vec<PartParams>, links: &[(u32, u32)]) -> Chain {
        let count = params.len();
        let (mut spans, mut joined) = (Vec::with_capacity(count), Vec::with_capacity(2 * links.len()));
        for i in 0..count as u32 {
            let from = joined.len() as u32;
            joined.extend(links.iter().filter(|(_, b)| *b == i).map(|(a, _)| *a));
            let between = joined.len() as u32;
            joined.extend(links.iter().filter(|(a, _)| *a == i).map(|(_, b)| *b));
            spans.push((from, between, joined.len() as u32));
        }
        // The shafts: what is joined, exhausts apart - they are on none,
        // and nothing is joined through them.
        let mut shaft = vec![NONE; count];
        let mut shafts = 0;
        let mut open = Vec::new();
        for start in 0..count {
            if shaft[start] != NONE || params[start].kind == JET_EXHAUST {
                continue;
            }
            shaft[start] = shafts;
            open.push(start);
            while let Some(i) = open.pop() {
                let (from, _, to) = spans[i];
                for &other in &joined[from as usize..to as usize] {
                    let other = other as usize;
                    if other < count && shaft[other] == NONE && params[other].kind != JET_EXHAUST {
                        shaft[other] = shafts;
                        open.push(other);
                    }
                }
            }
            shafts += 1;
        }
        Chain { parts: vec![Part::default(); count], params, spans, joined, shaft, shafts: vec![(0.0, 0.0); shafts as usize] }
    }

    /// The neighbours of a part toward the intake, and toward the
    /// exhaust.
    pub fn neighbours(&self, i: usize) -> (&[u32], &[u32]) {
        let (from, between, to) = self.spans[i];
        (&self.joined[from as usize..between as usize], &self.joined[between as usize..to as usize])
    }

    /// Every part that is joined to `i`, itself among them, exhausts too:
    /// what `sub_1402BD5C0` of v1.15.33 damages, through both lists of
    /// neighbours.
    pub fn joined(&self, i: usize) -> Vec<usize> {
        let mut met = vec![i];
        let mut at = 0;
        while let Some(&part) = met.get(at) {
            let (from, _, to) = self.spans[part];
            for &other in &self.joined[from as usize..to as usize] {
                if !met.contains(&(other as usize)) {
                    met.push(other as usize);
                }
            }
            at += 1;
        }
        met
    }

    /// `sub_140268E70`: a part evens out what it gives with what its
    /// neighbours toward the exhaust take, and what it takes with what
    /// those toward the intake give. It reads what they hold at this
    /// moment - of this tick for those that were ticked before it - so
    /// the order of the parts counts, by a few percent.
    fn average(&mut self, i: usize) {
        let (from, between, to) = self.spans[i];
        let mut part = self.parts[i];
        let (mut air, mut temp) = (part.air_in, part.temp_in);
        for &other in &self.joined[from as usize..between as usize] {
            air += self.parts[other as usize].air_out;
            temp += self.parts[other as usize].temp_out;
        }
        let before = (between - from + 1) as f32;
        let (air_in, temp_in) = (air / before, temp / before);
        let (mut air, mut temp) = (part.air_out, part.temp_out);
        for &other in &self.joined[between as usize..to as usize] {
            air += self.parts[other as usize].air_in;
            temp += self.parts[other as usize].temp_in;
        }
        let after = (to - between + 1) as f32;
        part.air_out = air / after;
        part.temp_out = temp / after;
        part.air_in = air_in;
        part.temp_in = temp_in;
        self.parts[i] = part;
    }

    /// Step B for the part `i` (`sub_140264760`). `buffer` is the jet
    /// fuel, in litres, in the part's own small buffer, which the fluid
    /// network fills: for a chamber `None` is the game's infinite fuel -
    /// it then burns without any - and for an exhaust with an afterburner
    /// `None` is no fuel line (infinite fuel does not feed that one).
    /// `slot` is the torque slot of a turbine that has one. An exhaust,
    /// and an intake with a fan, give a force.
    pub fn tick(
        &mut self,
        i: usize,
        input: &PartInput,
        body: &BodyFrame,
        buffer: Option<&mut f32>,
        slot: Option<&mut Slot>,
        electricity: &mut impl Electricity,
    ) -> Option<Push> {
        let p = self.params[i];
        let thick = jet_air(body.mass_height());
        let mut push = None;
        match p.kind {
            JET_INTAKE => {
                if !input.inside {
                    self.average(i);
                    let part = &mut self.parts[i];
                    let rel = body.turn(p.mount.position);
                    let axis = body.turn(p.mount.turn([0.0, p.mount.signs()[1], 0.0]));
                    // Ram air, and nothing else: no part needs it.
                    part.air_out = dot(axis, body.velocity_at(rel)) * RAM * thick;
                    part.prop_rotation += part.rps * 5.0 / 60.0;
                    let over = part.rps - FAN_FROM;
                    if p.fan && over > 0.0 {
                        // Each component `((a_i * over) * 2600) * thick`
                        // (0x1402676D7..0x1402676E1).
                        let force = axis.map(|a| a * over * FAN_THRUST * thick);
                        part.rps -= over * 0.1 / 60.0;
                        push = Some(Push { force: limited(force, THRUST_MOST, body.mass), at: body.point(rel), wake: Wake::OnChange });
                    }
                    if input.vehicle_damage {
                        part.struck = input.flooded && part.rps > STRUCK_FROM && !input.damaged;
                        if input.flooded {
                            part.rps *= FLOODED_KEEP;
                        }
                        // `powf(fminf(fmaxf(fmaxf(1 - x, 0.01), 0), 1), 0.1)`
                        // (0x140267601, 0x14026761B), applied with the game's
                        // vehicle damage only (0x1402678F5): 1 in clear air.
                        let open = crate::drive::bounded((1.0 - input.smoke).max(0.01), 0.0, 1.0);
                        part.rps = open.powf(0.1) * part.rps;
                    }
                }
            }
            JET_COMPRESSOR => {
                if input.on {
                    self.parts[i].rps += electricity.consume(STARTER_DRAW) * STARTER;
                }
                self.parts[i].rps *= COMPRESSOR_KEEP;
                self.average(i);
                let part = &mut self.parts[i];
                let moved = (part.rps * COMPRESSION - (part.air_out - part.air_in)) * COMPRESSOR_SHARE;
                part.air_in -= moved;
                part.air_out += moved;
                part.temp_out = part.temp_in;
                part.rps -= moved * COMPRESSOR_COST;
            }
            JET_CHAMBER => {
                self.average(i);
                let part = &mut self.parts[i];
                if part.rps <= IGNITION {
                    // No combustion: the air passes.
                    part.air_out = part.air_in;
                    part.air_in = 0.0;
                    part.temp_out = part.temp_in;
                } else {
                    // Bounded as the original bounds it (`fminf(fmaxf(x, 0), 1)`,
                    // 0x140266CCF): no number burns nothing.
                    let mut throttle = crate::drive::bounded(input.value, 0.0, 1.0);
                    let need = part.rps * FUEL;
                    if let Some(fuel) = buffer {
                        throttle = throttle.min(crate::drive::bounded(*fuel / need, 0.0, 1.0));
                        *fuel -= throttle * need;
                    }
                    part.air_out = throttle * part.rps * COMBUSTION + part.air_in;
                    part.air_in = 0.0;
                    part.temp_out = throttle * part.rps * HEAT + part.temp_in;
                }
            }
            JET_TURBINE => {
                self.average(i);
                let part = &mut self.parts[i];
                let taken = part.air_in * 0.5;
                // A damaged turbine drives nothing: the engine dies.
                if !input.damaged {
                    part.rps += taken * TURBINE_GAIN;
                }
                let lost = TURBINE_LOSS_MOST.min(part.rps / TURBINE_LOSS);
                part.generated = (part.rps.abs() * p.magnitude * lost).max(0.0);
                part.rps *= 1.0 - lost;
                part.air_out = part.air_in - taken;
                part.temp_out = part.temp_in;
                part.air_in *= 0.5;
                if let Some(slot) = slot {
                    if slot.joined() {
                        part.rps = slot.exchange(TURBINE_MASS, part.rps).max(0.0);
                    }
                }
            }
            JET_EXHAUST => {
                self.average(i);
                let part = &mut self.parts[i];
                let signs = p.mount.signs();
                // Into the engine: the nozzle opens toward the part's +y.
                let mut direction = [0.0, -signs[1], 0.0];
                if p.rotating {
                    // 0x140264D7A: no number turns the nozzle to -1.
                    let target = crate::drive::bounded(input.target, -1.0, 1.0) * PI;
                    let step = crate::drive::bounded(target - part.prop_rotation, -NOZZLE_STEP, NOZZLE_STEP);
                    if step != 0.0 {
                        part.prop_rotation += electricity.consume(NOZZLE_DRAW) * step;
                    }
                    // The part's -z, turned about its y.
                    let (s, c) = (signs[2] * signs[0] * part.prop_rotation).sin_cos();
                    direction = [-signs[2] * s, 0.0, -signs[2] * c];
                }
                // What it shows is the air before it is used up.
                part.air_out = part.air_in;
                part.temp_out = part.temp_in;
                if part.air_in > EXHAUST_FREE {
                    // Each component as the original multiplies it:
                    // `thick * ((d_i * over) * 32)` (0x140265684..0x14026569C).
                    let over = part.air_in - EXHAUST_FREE;
                    let mut force = body.turn(p.mount.turn(direction)).map(|d| thick * (d * over * EXHAUST_THRUST));
                    part.air_in = 0.0;
                    if let Some(k) = afterburner(input.on, input.held, buffer.map_or(0.0, |fuel| *fuel)) {
                        force = force.map(|f| k * f);
                    }
                    // `(open * F_i) * efficiency` (0x140265709..0x140265742):
                    // no number lets nothing through.
                    let open = crate::drive::bounded(1.0 - input.value, 0.0, 1.0);
                    let force = force.map(|f| open * f * p.efficiency);
                    // No gate of hull or water on an exhaust.
                    push = Some(Push { force: limited(force, THRUST_MOST, body.mass), at: body.point(body.turn(p.mount.position)), wake: Wake::OnChange });
                }
            }
            _ => return None,
        }
        let part = &mut self.parts[i];
        part.outputs = if p.kind == JET_INTAKE { [part.air_out, part.rps, 0.0] } else { [part.air_out, part.temp_out, part.rps] };
        part.rps_prev = part.rps;
        push
    }

    /// Step C for all parts (`sub_1402689E0`): those on one shaft share
    /// their speed. Each takes the mean of its own speed, counted twice,
    /// and the others' - so they differ a little, and their sum stays.
    pub fn settle(&mut self) {
        for shaft in &mut self.shafts {
            *shaft = (0.0, 0.0);
        }
        for (part, &shaft) in self.parts.iter().zip(&self.shaft) {
            if shaft != NONE {
                let sum = &mut self.shafts[shaft as usize];
                sum.0 += part.rps_prev;
                sum.1 += 1.0;
            }
        }
        for (part, &shaft) in self.parts.iter_mut().zip(&self.shaft) {
            if shaft != NONE {
                let (sum, count) = self.shafts[shaft as usize];
                if count > 1.0 {
                    part.rps = (part.rps + sum) / (count + 1.0);
                }
            }
        }
    }

    /// The mean speed of the shaft the part `i` is on; an exhaust's own.
    pub fn shaft_speed(&self, i: usize) -> f32 {
        let shaft = self.shaft[i];
        if shaft == NONE {
            return self.parts[i].rps;
        }
        let (mut sum, mut count) = (0.0, 0.0);
        for (part, _) in self.parts.iter().zip(&self.shaft).filter(|(_, s)| **s == shaft) {
            sum += part.rps;
            count += 1.0;
        }
        sum / count
    }
}

/// A jet part - or a duct - as a body has it, for finding what joins
/// what.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fitting<'a> {
    /// `jet_engine_component_type`; 5 is a duct.
    pub kind: u32,
    /// The component's place in the body's grid and its rotation, as the
    /// vehicle states them. Mirroring does not count here.
    pub voxel: [i32; 3],
    pub rotation: [i32; 9],
    /// The definition's faces toward the intake, and toward the exhaust.
    pub prev: &'a [JetFace],
    pub next: &'a [JetFace],
}

impl Fitting<'_> {
    fn turn(&self, v: [i32; 3]) -> [i32; 3] {
        let r = &self.rotation;
        [v[0] * r[0] + v[1] * r[3] + v[2] * r[6], v[0] * r[1] + v[1] * r[4] + v[2] * r[7], v[0] * r[2] + v[1] * r[5] + v[2] * r[8]]
    }

    /// A face in the body's grid: its cell and the way out of it.
    fn face(&self, face: &JetFace) -> ([i32; 3], [i32; 3]) {
        let at = self.turn(face.position);
        ([self.voxel[0] + at[0], self.voxel[1] + at[1], self.voxel[2] + at[2]], self.turn(face.normal))
    }
}

/// What joins what among the jet parts of a body (`sub_1403C31F0`,
/// `sub_1403C35F0`): `(a, b)` for every face of `a` toward the exhaust
/// that meets, cell against cell and facing each other, a face of `b`
/// toward the intake - or a duct, through which it is followed on, out of
/// each of the duct's other faces. `occupant` tells which fitting, if
/// any, has a voxel in a cell of the body's grid. The numbers are places
/// in `fittings`; ducts are among the fittings and never in the result.
///
/// Read once in the original, and not tried against a vehicle.
pub fn links(fittings: &[Fitting], occupant: impl Fn([i32; 3]) -> Option<usize>) -> Vec<(u32, u32)> {
    let mut found = Vec::new();
    let mut visited = Vec::new();
    for (a, fitting) in fittings.iter().enumerate() {
        if fitting.kind > JET_TURBINE {
            continue;
        }
        for face in fitting.next {
            let (cell, way) = fitting.face(face);
            visited.clear();
            follow(fittings, &occupant, cell, way, &mut visited, &mut |b| found.push((a as u32, b as u32)));
        }
    }
    found
}

fn follow(fittings: &[Fitting], occupant: &impl Fn([i32; 3]) -> Option<usize>, cell: [i32; 3], way: [i32; 3], visited: &mut Vec<usize>, found: &mut impl FnMut(usize)) {
    let beyond = [cell[0] + way[0], cell[1] + way[1], cell[2] + way[2]];
    let back = [-way[0], -way[1], -way[2]];
    let Some(b) = occupant(beyond).filter(|b| *b < fittings.len() && !visited.contains(b)) else { return };
    let other = &fittings[b];
    if other.prev.iter().any(|face| other.face(face) == (beyond, back)) {
        found(b);
    }
    if other.kind != JET_DUCT {
        return;
    }
    // A duct: all of its faces are in its second list.
    if let Some(entered) = other.next.iter().position(|face| other.face(face) == (beyond, back)) {
        visited.push(b);
        for (k, face) in other.next.iter().enumerate() {
            if k != entered {
                let (cell, way) = other.face(face);
                follow(fittings, occupant, cell, way, visited, found);
            }
        }
    }
}

/// The kinds, for those who build a chain by hand.
pub use crate::flight::attributes::{JET_CHAMBER as CHAMBER, JET_COMPRESSOR as COMPRESSOR, JET_EXHAUST as EXHAUST, JET_INTAKE as INTAKE, JET_TURBINE as TURBINE};

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::torque::Net;
    use crate::drive::{length, Infinite, Unpowered};

    /// A part of the kind, its y along the body's -z: an exhaust then
    /// pushes its vehicle toward +z.
    fn part(kind: u32) -> PartParams {
        PartParams { kind, mount: Mount::new([0, 0, -4 * kind as i32], [1, 0, 0, 0, 0, -1, 0, 1, 0], 0, [0.0; 3]), fan: false, rotating: false, efficiency: 1.0, magnitude: 0.025 }
    }

    /// Compressor, chamber, turbine, exhaust: the smallest jet.
    fn smallest() -> Chain {
        Chain::new(vec![part(COMPRESSOR), part(CHAMBER), part(TURBINE), part(EXHAUST)], &[(0, 1), (1, 2), (2, 3)])
    }

    fn stand(y: f64) -> BodyFrame {
        BodyFrame::new([0.0, y, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1e9)
    }

    /// One tick of a chain standing at sea level with infinite fuel and
    /// electricity: the thrust of its last part, along the body's z.
    fn run(chain: &mut Chain, starter: bool, throttle: f32) -> f32 {
        let mut thrust = 0.0;
        for i in 0..chain.parts.len() {
            let input = PartInput { on: starter && chain.params[i].kind == COMPRESSOR, value: if chain.params[i].kind == CHAMBER { throttle } else { 0.0 }, ..PartInput::default() };
            if let Some(push) = chain.tick(i, &input, &stand(0.0), None, None, &mut Infinite) {
                thrust = push.force[2];
            }
        }
        chain.settle();
        thrust
    }

    fn mean(chain: &Chain) -> f32 {
        chain.shaft_speed(0)
    }

    #[test]
    fn a_chain_knows_its_neighbours_and_its_shafts() {
        // Two engines side by side, the second with an intake, both into
        // one exhaust: places 0-2 and 3-6, exhaust 7.
        let kinds = [COMPRESSOR, CHAMBER, TURBINE, INTAKE, COMPRESSOR, CHAMBER, TURBINE, EXHAUST];
        let chain = Chain::new(kinds.map(part).to_vec(), &[(0, 1), (1, 2), (2, 7), (3, 4), (4, 5), (5, 6), (6, 7)]);
        assert_eq!(chain.neighbours(0), (&[][..], &[1][..]));
        assert_eq!(chain.neighbours(5), (&[4][..], &[6][..]));
        assert_eq!(chain.neighbours(7), (&[2, 6][..], &[][..]));
        // The exhaust joins no shafts: two of them.
        assert_eq!(chain.shaft, [0, 0, 0, 1, 1, 1, 1, NONE]);
        // Sharing keeps a shaft's sum, and leaves the other alone.
        let mut chain = chain;
        for (i, rps) in [(3, 8.0), (4, 2.0), (5, 0.0), (6, 2.0), (0, 5.0), (7, 9.0)] {
            chain.parts[i].rps = rps;
            chain.parts[i].rps_prev = rps;
        }
        chain.settle();
        // (2 * own + the others) / (N + 1).
        assert_eq!(chain.parts[3..7].iter().map(|p| p.rps).collect::<Vec<_>>(), [4.0, 2.8, 2.4, 2.8]);
        assert_eq!((chain.parts[0].rps, chain.parts[1].rps, chain.parts[7].rps), (2.5, 1.25, 9.0));
        assert!((chain.shaft_speed(4) - 3.0).abs() < 1e-6 && chain.shaft_speed(7) == 9.0);
        // A part alone keeps its speed.
        let mut lone = Chain::new(vec![part(TURBINE)], &[]);
        lone.parts[0].rps = 7.0;
        lone.parts[0].rps_prev = 7.0;
        lone.settle();
        assert_eq!(lone.parts[0].rps, 7.0);
    }

    #[test]
    fn the_smallest_jet_starts_and_runs_as_the_note_works_out() {
        // flight.md 5.3, at full throttle, the starter on until the shaft
        // turns twice a second: combustion from half a turn a second
        // after 3.6 s, first thrust after 5.3 s, 50 turns a second and
        // 389 kN after 11.1 s, 100 and 815 kN after 12.7 s. (The note's
        // "about 3.9" turns a second at the first thrust is not what its
        // own script gives: the shaft's mean is just under 2 there, as
        // here.)
        let mut chain = smallest();
        let mut starter = true;
        let (mut burning, mut pushing, mut fifty, mut hundred) = (None, None, None, None);
        for tick in 1..=900 {
            let thrust = run(&mut chain, starter, 1.0);
            let turns = mean(&chain);
            if turns > 2.0 {
                starter = false;
            }
            if burning.is_none() && chain.parts[1].rps > 0.5 {
                burning = Some(tick);
            }
            if pushing.is_none() && thrust > 0.0 {
                pushing = Some((tick, turns));
            }
            if fifty.is_none() && turns > 50.0 {
                fifty = Some((tick, thrust));
            }
            if hundred.is_none() && turns > 100.0 {
                hundred = Some((tick, thrust));
            }
        }
        let (burning, pushing, fifty, hundred) = (burning.unwrap(), pushing.unwrap(), fifty.unwrap(), hundred.unwrap());
        eprintln!(
            "vehicle smallest jet at full throttle: burning after {burning} ticks, pushing after {} at {:.2} turns a second, 50 turns after {} with {:.0} kN, 100 after {} with {:.0} kN",
            pushing.0,
            pushing.1,
            fifty.0,
            fifty.1 / 1000.0,
            hundred.0,
            hundred.1 / 1000.0
        );
        let near = |ticks: i32, seconds: f32| (ticks as f32 / 60.0 - seconds).abs() < 0.04 * seconds + 0.06;
        assert!(near(burning, 3.6) && near(pushing.0, 5.3) && (pushing.1 - 1.95).abs() < 0.2, "{burning} {pushing:?}");
        assert!(near(fifty.0, 11.1) && (fifty.1 / 1000.0 - 389.0).abs() < 0.05 * 389.0, "{fifty:?}");
        assert!(near(hundred.0, 12.7) && (hundred.1 / 1000.0 - 815.0).abs() < 0.05 * 815.0, "{hundred:?}");
        // It shows what it does: air and temperature along the chain,
        // the shaft's speed on every part.
        let [compressor, chamber, turbine, exhaust] = [0, 1, 2, 3].map(|i| chain.parts[i]);
        assert!(chamber.outputs[0] > compressor.outputs[0] && chamber.outputs[1] > 0.0 && exhaust.outputs[0] > 1000.0);
        assert!((turbine.outputs[2] - turbine.rps_prev).abs() < 1e-6 && turbine.generated > 0.0 && exhaust.air_in == 0.0);
    }

    /// The shaft's speed and the thrust a chain settles at.
    fn steady(mut chain: Chain, throttle: f32) -> (f32, f32) {
        let mut starter = true;
        let mut thrust = 0.0;
        for _ in 0..20_000 {
            thrust = run(&mut chain, starter, throttle);
            starter &= mean(&chain) <= 2.0;
        }
        (mean(&chain), thrust)
    }

    #[test]
    fn a_jet_settles_by_its_throttle() {
        // flight.md 5.3: 0.3 -> 19.7 turns a second and 18 kN, 0.5 -> 95.8
        // and 377 kN, 0.75 -> 187.6 and 1.17 MN; below 0.28 it dies.
        for (throttle, rps, kilonewtons) in [(0.3, 19.7, 18.0), (0.5, 95.8, 377.0), (0.75, 187.6, 1170.0)] {
            let (turns, thrust) = steady(smallest(), throttle);
            eprintln!("vehicle smallest jet at throttle {throttle}: {turns:.1} turns a second, {:.0} kN", thrust / 1000.0);
            assert!((turns - rps).abs() < 0.03 * rps && (thrust / 1000.0 - kilonewtons).abs() < 0.06 * kilonewtons, "{throttle}: {turns} {thrust}");
        }
        let mut chain = smallest();
        let mut thrust = 0.0;
        for tick in 0..20_000 {
            thrust = run(&mut chain, tick < 4000, 0.2);
        }
        assert!(mean(&chain) < 0.5 && thrust == 0.0, "{} {thrust}", mean(&chain));
        // The starter alone brings it to about one turn a second; without
        // electricity, to nothing.
        let mut chain = smallest();
        for _ in 0..3000 {
            run(&mut chain, true, 0.0);
        }
        assert!((mean(&chain) - 0.98).abs() < 0.03, "{}", mean(&chain));
        let mut dead = smallest();
        dead.tick(0, &PartInput { on: true, ..PartInput::default() }, &stand(0.0), None, None, &mut Unpowered);
        assert_eq!(dead.parts[0].rps, 0.0);
        // An intake is one more thing to turn: slower up.
        let with_intake = || Chain::new(vec![part(INTAKE), part(COMPRESSOR), part(CHAMBER), part(TURBINE), part(EXHAUST)], &[(0, 1), (1, 2), (2, 3), (3, 4)]);
        let spool = |mut chain: Chain| {
            let mut starter = true;
            (1..4000).find(|_| {
                run(&mut chain, starter, 1.0);
                starter &= mean(&chain) <= 2.0;
                mean(&chain) > 50.0
            })
        };
        let (bare, fed) = (spool(smallest()).unwrap(), spool(with_intake()).unwrap());
        eprintln!("vehicle smallest jet to 50 turns a second: {bare} ticks, with an intake {fed}");
        assert!(fed as f32 > 1.1 * bare as f32 && (fed as f32) < 2.0 * bare as f32, "{bare} {fed}");
    }

    /// An exhaust alone, given `air` to push with.
    fn pushed(p: PartParams, air: f32, input: &PartInput, body: &BodyFrame, buffer: Option<&mut f32>) -> (Option<Push>, Part) {
        let mut chain = Chain::new(vec![p], &[]);
        chain.parts[0].air_in = air;
        let push = chain.tick(0, input, body, buffer, None, &mut Infinite);
        (push, chain.parts[0])
    }

    #[test]
    fn an_exhaust_turns_air_into_thrust() {
        let idle = PartInput::default();
        // 32 N for each unit above 1000, into the engine - away from its
        // +y, which here lies along the body's -z - at its origin.
        let (push, part) = pushed(part(EXHAUST), 3500.0, &idle, &stand(0.0), None);
        let push = push.unwrap();
        assert!(length(crate::drive::sub(push.force, [0.0, 0.0, 80_000.0])) < 0.01 && push.at == [0.0, 0.0, -4.0] && push.wake == Wake::OnChange, "{push:?}");
        assert_eq!((part.air_in, part.air_out, part.outputs[0]), (0.0, 3500.0, 3500.0));
        // Nothing at 1000 or below, and the air stays.
        let (push, part) = pushed(self::part(EXHAUST), 1000.0, &idle, &stand(0.0), None);
        assert!(push.is_none() && part.air_in == 1000.0);
        // Less the higher it is, evenly, to nothing at 26 667 m.
        let at = |y: f64| pushed(self::part(EXHAUST), 3500.0, &idle, &stand(y), None).0.unwrap().force[2];
        assert!((at(8000.0) - 56_000.0).abs() < 1.0 && at(30_000.0) == 0.0);
        // It goes by the height of the centre of mass (`a5+128`).
        let hung = BodyFrame { mass_centre: [0.0, -4000.0, 0.0], ..stand(12_000.0) };
        assert_eq!(pushed(self::part(EXHAUST), 3500.0, &idle, &hung, None).0.unwrap().force[2], at(8000.0));
        // The spoiler takes of it; a light vehicle gets 100 m/s2 at most.
        let spoiled = PartInput { value: 0.25, ..idle };
        assert!((pushed(self::part(EXHAUST), 3500.0, &spoiled, &stand(0.0), None).0.unwrap().force[2] - 60_000.0).abs() < 0.01);
        let mut light = stand(0.0);
        light.mass = 500.0;
        assert!((pushed(self::part(EXHAUST), 3500.0, &idle, &light, None).0.unwrap().force[2] - 50_000.0).abs() < 0.01);
        // The afterburner, as it was read: with anything in its buffer, the
        // thrust times `(litres / 0.001) * 0.5 + 1` of the jet fuel standing
        // in it, of which nothing is burnt.
        let burner = PartInput { on: true, held: 0.1, ..idle };
        let mut fuel = 0.1;
        let (push, _) = pushed(self::part(EXHAUST), 3500.0, &burner, &stand(0.0), Some(&mut fuel));
        assert!((push.unwrap().force[2] / 80_000.0 - 51.0).abs() < 1e-3 && fuel == 0.1);
        assert_eq!((afterburner(true, 0.0, 1.0), afterburner(false, 1.0, 1.0)), (None, None));
        assert_eq!((afterburner(true, f32::NAN, 0.0), afterburner(true, 0.5, 0.002)), (Some(1.0), Some(2.0)));
        let empty = PartInput { on: true, ..idle };
        assert!((pushed(self::part(EXHAUST), 3500.0, &empty, &stand(0.0), Some(&mut fuel)).0.unwrap().force[2] - 80_000.0).abs() < 0.01);
        // Without a fuel line, or switched off, it is an exhaust.
        assert!((pushed(self::part(EXHAUST), 3500.0, &burner, &stand(0.0), None).0.unwrap().force[2] - 80_000.0).abs() < 0.01);
        let mut fuel = 0.1;
        assert!((pushed(self::part(EXHAUST), 3500.0, &idle, &stand(0.0), Some(&mut fuel)).0.unwrap().force[2] - 80_000.0).abs() < 0.01);
        // A turning nozzle pushes toward the part's -z, and comes round
        // by 3 degrees a tick: half a turn for an input of 1.
        let turning = PartParams { rotating: true, mount: Mount::new([0, 0, 0], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0, [0.0; 3]), ..self::part(EXHAUST) };
        let mut chain = Chain::new(vec![turning], &[]);
        chain.parts[0].air_in = 3500.0;
        let first = chain.tick(0, &idle, &stand(0.0), None, None, &mut Infinite).unwrap();
        assert!(length(crate::drive::sub(first.force, [0.0, 0.0, -80_000.0])) < 0.01, "{first:?}");
        let round = PartInput { target: 1.0, ..idle };
        for _ in 0..30 {
            chain.tick(0, &round, &stand(0.0), None, None, &mut Infinite);
        }
        assert!((chain.parts[0].prop_rotation - PI / 2.0).abs() < 1e-3);
        chain.parts[0].air_in = 3500.0;
        let side = chain.tick(0, &round, &stand(0.0), None, None, &mut Infinite).unwrap();
        assert!(side.force[0] < -79_000.0 && side.force[2].abs() < 6000.0, "{side:?}");
        for _ in 0..40 {
            chain.tick(0, &round, &stand(0.0), None, None, &mut Infinite);
        }
        assert!((chain.parts[0].prop_rotation - PI).abs() < 1e-4);
        // Without electricity the nozzle stays.
        chain.tick(0, &idle, &stand(0.0), None, None, &mut Unpowered);
        assert!((chain.parts[0].prop_rotation - PI).abs() < 1e-4);
        // Told no number, the nozzle turns toward -1 and the spoiler lets
        // nothing through, as the original's bounds have it.
        let nan = PartInput { target: f32::NAN, value: f32::NAN, ..idle };
        chain.tick(0, &nan, &stand(0.0), None, None, &mut Infinite);
        assert!((chain.parts[0].prop_rotation - (PI - 3f32.to_radians())).abs() < 1e-4, "{}", chain.parts[0].prop_rotation);
        chain.parts[0].air_in = 3500.0;
        assert!(chain.tick(0, &nan, &stand(0.0), None, None, &mut Infinite).unwrap().force.iter().all(|f| *f == 0.0));
    }

    #[test]
    fn an_exhaust_mirrored_in_its_y_pushes_the_other_way_and_a_fan_slows_every_tick() {
        // read_aero.md 5.3: the exhaust's push is R (0, -sy, 0), at its
        // origin; a mirror in x or z leaves it.
        let idle = PartInput::default();
        let mirrored = |mirror: u8| PartParams { mount: Mount::new([0, 0, -16], [1, 0, 0, 0, 0, -1, 0, 1, 0], mirror, [0.0; 3]), ..part(EXHAUST) };
        let force = |mirror: u8| pushed(mirrored(mirror), 3500.0, &idle, &stand(0.0), None).0.unwrap().force;
        assert!(length(crate::drive::sub(force(0), [0.0, 0.0, 80_000.0])) < 0.01);
        assert!(length(crate::drive::sub(force(2), [0.0, 0.0, -80_000.0])) < 0.01, "{:?}", force(2));
        assert_eq!((force(1), force(4)), (force(0), force(0)));
        // A large intake is a fan: above 5 turns a second it pushes along
        // R (0, sy, 0) with 2600 N for each turn over, and loses a tenth of
        // that over each second, a sixtieth of it every tick; its ram air
        // is a tenth of the speed along its axis.
        let fan = PartParams { fan: true, ..part(INTAKE) };
        let mut chain = Chain::new(vec![fan], &[]);
        chain.parts[0].rps = 25.0;
        let going = BodyFrame::new([0.0; 3], [0.0, 0.0, 0.0, 1.0], [0.0, 0.0, -30.0], [0.0; 3], 1e9);
        let push = chain.tick(0, &idle, &going, None, None, &mut Infinite).unwrap();
        assert!((push.force[2] + 20.0 * 2600.0).abs() < 0.5 && push.force[0] == 0.0, "{push:?}");
        assert!((chain.parts[0].rps - (25.0 - 20.0 * 0.1 / 60.0)).abs() < 1e-5 && (chain.parts[0].air_out - 3.0).abs() < 1e-5, "{:?}", chain.parts[0]);
        // At 5 or below it neither pushes nor slows; flooded it keeps 0.8.
        chain.parts[0].rps = 5.0;
        assert!(chain.tick(0, &idle, &going, None, None, &mut Infinite).is_none() && chain.parts[0].rps == 5.0);
        chain.parts[0].rps = 4.0;
        chain.tick(0, &PartInput { flooded: true, vehicle_damage: true, ..idle }, &going, None, None, &mut Infinite);
        assert!((chain.parts[0].rps - 3.2).abs() < 1e-6);
        // In a compartment an intake does nothing at all.
        chain.parts[0].rps = 25.0;
        assert!(chain.tick(0, &PartInput { inside: true, ..idle }, &going, None, None, &mut Infinite).is_none() && chain.parts[0].rps == 25.0);
    }

    #[test]
    fn the_other_parts_do_their_one_thing() {
        // A chamber burns fuel out of its buffer when it has to, and
        // only what is there.
        let mut chain = Chain::new(vec![part(CHAMBER)], &[]);
        chain.parts[0].rps = 100.0;
        let full = PartInput { value: 1.0, ..PartInput::default() };
        let mut fuel = 0.05;
        chain.tick(0, &full, &stand(0.0), Some(&mut fuel), None, &mut Infinite);
        assert!((chain.parts[0].air_out - 160_000.0).abs() < 1.0 && (fuel - 0.03).abs() < 1e-6 && (chain.parts[0].temp_out - 10.0).abs() < 1e-5);
        let mut fuel = 0.005;
        chain.parts[0].air_out = 0.0;
        chain.tick(0, &full, &stand(0.0), Some(&mut fuel), None, &mut Infinite);
        assert!((chain.parts[0].air_out - 40_000.0).abs() < 1.0 && fuel.abs() < 1e-7);
        // Too slow, it burns nothing and lets the air by.
        chain.parts[0] = Part { rps: 0.5, air_in: 30.0, ..Part::default() };
        chain.tick(0, &full, &stand(0.0), None, None, &mut Infinite);
        assert_eq!((chain.parts[0].air_out, chain.parts[0].air_in), (30.0, 0.0));
        // A turbine takes half the air that reaches it; damaged, it lets
        // it by for nothing. On a torque island it turns with the island.
        let mut chain = Chain::new(vec![part(TURBINE)], &[]);
        chain.parts[0].air_in = 20_000.0;
        chain.tick(0, &PartInput::default(), &stand(0.0), None, None, &mut Infinite);
        let turbine = chain.parts[0];
        assert!((turbine.rps - 0.75 * (1.0 - 0.000075)).abs() < 1e-6 && turbine.air_out == 10_000.0 && turbine.air_in == 10_000.0, "{turbine:?}");
        chain.parts[0] = Part { air_in: 20_000.0, ..Part::default() };
        chain.tick(0, &PartInput { damaged: true, ..PartInput::default() }, &stand(0.0), None, None, &mut Infinite);
        assert_eq!(chain.parts[0].rps, 0.0);
        let mut net = Net::new(&[0], 1);
        net.islands[0].rps = 3.0;
        net.solve();
        chain.parts[0] = Part { rps: 50.0, ..Part::default() };
        chain.tick(0, &PartInput::default(), &stand(0.0), None, Some(&mut net.slots[0]), &mut Infinite);
        assert!(chain.parts[0].rps == 3.0 && net.slots[0].mass == 160.0 && (net.slots[0].demand - 50.0 * 0.995).abs() < 1e-4);
        // An intake gives ram air by its speed forward - along its y -
        // and one with a fan pushes that way when it turns faster than 5
        // times a second.
        let fan = PartParams { fan: true, ..part(INTAKE) };
        let mut chain = Chain::new(vec![fan], &[]);
        chain.parts[0].rps = 25.0;
        let mut going = stand(0.0);
        going.velocity = [0.0, 0.0, -30.0];
        let push = chain.tick(0, &PartInput::default(), &going, None, None, &mut Infinite).unwrap();
        assert!((chain.parts[0].air_out - 3.0).abs() < 1e-5 && (push.force[2] + 52_000.0).abs() < 0.1, "{push:?}");
        assert!((chain.parts[0].rps - (25.0 - 20.0 / 600.0)).abs() < 1e-5 && chain.parts[0].outputs == [chain.parts[0].air_out, chain.parts[0].rps, 0.0]);
        // Under water, with vehicle damage on, it is braked; inside a hull
        // it does nothing at all.
        chain.tick(0, &PartInput { flooded: true, vehicle_damage: true, ..PartInput::default() }, &going, None, None, &mut Infinite);
        assert!(chain.parts[0].rps < 20.0);
        // Smoke at it brakes it with vehicle damage on, by
        // `powf(max(1 - x, 0.01), 0.1)` a tick; clear air does not.
        let mut chain = Chain::new(vec![part(INTAKE)], &[]);
        chain.parts[0].rps = 20.0;
        let was = chain.parts[0].rps;
        chain.tick(0, &PartInput { vehicle_damage: true, ..PartInput::default() }, &stand(0.0), None, None, &mut Infinite);
        assert_eq!(chain.parts[0].rps, was);
        chain.tick(0, &PartInput { vehicle_damage: true, smoke: 2.0, ..PartInput::default() }, &stand(0.0), None, None, &mut Infinite);
        assert!((chain.parts[0].rps - was * 0.01f32.powf(0.1)).abs() < 1e-4, "{}", chain.parts[0].rps);
        let was = chain.parts[0].rps;
        chain.tick(0, &PartInput { smoke: 2.0, ..PartInput::default() }, &stand(0.0), None, None, &mut Infinite);
        assert_eq!(chain.parts[0].rps, was);
        let before = chain.parts[0];
        assert_eq!(chain.tick(0, &PartInput { inside: true, ..PartInput::default() }, &going, None, None, &mut Infinite), None);
        assert_eq!((chain.parts[0].rps, chain.parts[0].air_out), (before.rps, before.air_out));
    }

    #[test]
    fn faces_that_meet_join_parts_and_ducts_pass_them_on() {
        // Along the body's y: a compressor (cells -2 to 2), a chamber
        // above it, a duct, a turbine; beside the duct, out of its side,
        // a second turbine. Faces as the game's definitions have them.
        let through = [JetFace { position: [0, -1, 0], normal: [0, -1, 0] }];
        let onward = [JetFace { position: [0, 1, 0], normal: [0, 1, 0] }];
        let long = ([JetFace { position: [0, -2, 0], normal: [0, -1, 0] }], [JetFace { position: [0, 2, 0], normal: [0, 1, 0] }]);
        let tee = [JetFace { position: [0, 0, 0], normal: [0, -1, 0] }, JetFace { position: [0, 0, 0], normal: [0, 1, 0] }, JetFace { position: [0, 0, 0], normal: [1, 0, 0] }];
        let upright = [1, 0, 0, 0, 1, 0, 0, 0, 1];
        // Turned a quarter about z: its y along the body's x.
        let sideways = [0, -1, 0, 1, 0, 0, 0, 0, 1];
        let fittings = [
            Fitting { kind: JET_COMPRESSOR, voxel: [0, 0, 0], rotation: upright, prev: &long.0, next: &long.1 },
            Fitting { kind: JET_CHAMBER, voxel: [0, 4, 0], rotation: upright, prev: &through, next: &onward },
            Fitting { kind: JET_DUCT, voxel: [0, 6, 0], rotation: upright, prev: &[], next: &tee },
            Fitting { kind: JET_TURBINE, voxel: [0, 8, 0], rotation: upright, prev: &through, next: &onward },
            Fitting { kind: JET_TURBINE, voxel: [2, 6, 0], rotation: sideways, prev: &through, next: &onward },
            // An exhaust that faces the wrong way: its face does not meet
            // the first turbine's.
            Fitting { kind: JET_EXHAUST, voxel: [0, 10, 0], rotation: sideways, prev: &[JetFace { position: [0, 0, 0], normal: [0, -1, 0] }], next: &[] },
        ];
        let cells: Vec<([i32; 3], usize)> = vec![
            ([0, -2, 0], 0), ([0, -1, 0], 0), ([0, 0, 0], 0), ([0, 1, 0], 0), ([0, 2, 0], 0),
            ([0, 3, 0], 1), ([0, 4, 0], 1), ([0, 5, 0], 1),
            ([0, 6, 0], 2),
            ([0, 7, 0], 3), ([0, 8, 0], 3), ([0, 9, 0], 3),
            ([1, 6, 0], 4), ([2, 6, 0], 4), ([3, 6, 0], 4),
            ([0, 10, 0], 5),
        ];
        let occupant = |cell: [i32; 3]| cells.iter().find(|(at, _)| *at == cell).map(|(_, i)| *i);
        // The compressor into the chamber, the chamber through the duct
        // into both turbines; nothing into the exhaust.
        assert_eq!(links(&fittings, occupant), [(0, 1), (1, 3), (1, 4)]);
        // Turned round, the exhaust is met.
        let mut turned = fittings;
        turned[5].rotation = upright;
        assert_eq!(links(&turned, occupant), [(0, 1), (1, 3), (1, 4), (3, 5)]);
    }
}
