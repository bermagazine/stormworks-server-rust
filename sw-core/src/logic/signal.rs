//! Parts whose logic talks to the world or to other vehicles without
//! being class-16 sensors: radios (class 45), advanced radars (56),
//! monitors (43), cameras (42), the viewing scope (64), the flare
//! launcher (49) and the vehicle tool (58).
//!
//! `reference/notes/radio_radar_io.md` is the reading of the original
//! this follows; each tick below names its section. What crosses
//! vehicles goes through [`Sensing`]: a radio leaves its record for the
//! board ([`Sensing::put_radio`]), which matches them with
//! [`match_radios`] once every vehicle has ticked and hands each what it
//! hears ([`super::Logic::hear_radios`]). An advanced radar reads the
//! world's one list of bodies ([`Sensing::targets`]).
//!
//! Cost: nothing here allocates; a vehicle without these parts has none
//! of them in its lists. What was not confirmed is in a named constant
//! marked `UNVERIFIED`.

use super::gate::{clean, TURN};
use super::sensor::{apart, LaserSpot, Sensing, SHORT_OF};
use crate::blueprint::SignalSettings;
use crate::chip::Composite;
use crate::definition::ComponentDefinition;
use crate::drive::power::{Grid, NONE};
use crate::drive::{add, dot, scale, turned, BodyFrame, Mount, V3};
use crate::xml::Tag;

pub const CLASS_CAMERA: u32 = 42;
pub const CLASS_MONITOR: u32 = 43;
pub const CLASS_RADIO: u32 = 45;
pub const CLASS_FLARE: u32 = 49;
pub const CLASS_RADAR: u32 = 56;
pub const CLASS_TOOL: u32 = 58;
pub const CLASS_SCOPE: u32 = 64;

/// Whether a class is one of this module's.
pub fn is_signal(class: u32) -> bool {
    matches!(class, CLASS_CAMERA | CLASS_MONITOR | CLASS_RADIO | CLASS_FLARE | CLASS_RADAR | CLASS_TOOL | CLASS_SCOPE)
}

use super::{COMPOSITE, NUMBER, ON_OFF};

/// The slots of each class, in the order [`Signal::new`] takes them: the
/// n-th slot of a direction and kind is bound to the n-th node of that
/// direction and kind.
pub fn slots(class: u32) -> &'static [(bool, u32)] {
    match class {
        // 2.2: data in, data out, three number inputs (frequency, and a
        // dish's pitch and yaw), signal strength, transmit mode.
        CLASS_RADIO => &[(false, COMPOSITE), (true, COMPOSITE), (false, NUMBER), (false, NUMBER), (false, NUMBER), (true, NUMBER), (false, ON_OFF)],
        // 3.2: activate, data, missile, rotation, gimbal, wavelength.
        CLASS_RADAR => &[(false, ON_OFF), (true, COMPOSITE), (true, COMPOSITE), (true, NUMBER), (false, COMPOSITE), (false, NUMBER)],
        // 4.1: touch composite, power switch.
        CLASS_MONITOR => &[(true, COMPOSITE), (false, ON_OFF)],
        // 5: ir, laser, stabilised, tracking; fov, yaw, pitch,
        // wavelength; pivot; distance; composite out.
        CLASS_CAMERA => &[
            (false, ON_OFF),
            (false, ON_OFF),
            (false, ON_OFF),
            (false, ON_OFF),
            (false, NUMBER),
            (false, NUMBER),
            (false, NUMBER),
            (false, NUMBER),
            (false, COMPOSITE),
            (true, NUMBER),
            (true, COMPOSITE),
        ],
        // 6.
        CLASS_SCOPE => &[(true, ON_OFF)],
        CLASS_FLARE => &[(false, ON_OFF), (true, ON_OFF)],
        CLASS_TOOL => &[(false, ON_OFF), (false, NUMBER)],
        _ => &[],
    }
}

/// What this module reads of a definition beyond what others do.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Attributes {
    /// `rx_range` (def+11376): a radio's range in metres.
    pub rx_range: f32,
    /// `radar_speed` (def+11392) and `radar_type` (def+11420) of an
    /// advanced radar: 0 a radar looking along +z, 1 a missile's looking
    /// along +y, 2 the laser seeker.
    pub radar_speed: f32,
    pub radar_type: u32,
    /// `monitor_inset` (def+10496).
    pub monitor_inset: f32,
    /// `<voxel_min>` and `<voxel_max>` (def+0xC0, +0xCC; `sub_14022AFB0`
    /// reads them as integers, 0 when left out).
    pub voxel_min: [i32; 3],
    pub voxel_max: [i32; 3],
}

impl Attributes {
    pub fn read(&mut self, path: &[&str], tag: &Tag) {
        if let ([], "definition") = (path, tag.name) {
            let number = |name: &str| tag.get(name).and_then(|t| t.trim().parse::<f32>().ok()).filter(|v| v.is_finite()).unwrap_or(0.0);
            self.rx_range = number("rx_range");
            self.radar_speed = number("radar_speed");
            self.radar_type = tag.get("radar_type").and_then(|t| t.trim().parse().ok()).unwrap_or(0);
            self.monitor_inset = number("monitor_inset");
        }
        if let (["definition"], "voxel_min" | "voxel_max") = (path, tag.name) {
            let at = ["x", "y", "z"].map(|k| tag.get(k).and_then(|t| t.trim().parse::<i32>().ok()).unwrap_or(0));
            if tag.name == "voxel_min" {
                self.voxel_min = at;
            } else {
                self.voxel_max = at;
            }
        }
    }
}

/// Definition flags (`def+648`) of a radio (2.2).
pub const RADIO_SENDS: u64 = 0x200_0000;
pub const RADIO_RECEIVES: u64 = 0x100_0000;
pub const RADIO_VIDEO: u64 = 0x400_0000;
pub const RADIO_DATA: u64 = 0x1000_0000;
pub const RADIO_DISH: u64 = 0x8000_0000;
/// The record's flags (comp+2516).
pub const REC_RECEIVES: u8 = 2;
pub const REC_SENDS: u8 = 4;
pub const REC_VIDEO: u8 = 8;
pub const REC_DATA: u8 = 16;
pub const REC_DISH: u8 = 32;
/// Definition flags of a camera (5).
pub const CAMERA_GIMBAL: u64 = 0x100;
pub const CAMERA_LASER: u64 = 0x800_0000;
pub const CAMERA_PIVOT: u64 = 0x4_0000;

/// The axis a directional radio's dish points along, in the component:
/// `R.dir = unit(W * Ry(yaw 2pi) * Rz(pitch 2pi) * (0, 1, 0))`
/// (`sub_140346850`, 0x140346D3D..0x140346EA9): +y turned about z by the
/// pitch first, then about y by the yaw.
pub const DISH_AXIS: V3 = [0.0, 1.0, 0.0];
/// UNVERIFIED (2.6): the DLC test of directional radios is taken as
/// passed.
pub const DIRECTIONAL_DLC: bool = true;
/// An advanced radar whose document states no field of view: the
/// reader's default (`sub_1402CACB0`, `sub_140709B70(.., 0.0)`). Its reach
/// is then endless and its interval 1 (`sub_1402CAB30`: `(int)floorf(inf)`
/// is below 1), and with no width it sees nothing off its axis.
pub const DEFAULT_FOV: f32 = 0.0;
/// `m_sweep_speed` and `m_sweep_limit` left out of the document: the
/// reader (`sub_1402CACB0`, `sub_14071C700`) does not touch a missing
/// element, so the constructor's stay (`sub_1402CA460`: limit +0x438 = 0,
/// speed +0x450 = 1.0, 0x1402CA63A / 0x1402CA66C).
pub const DEFAULT_SWEEP_SPEED: f32 = 1.0;
pub const DEFAULT_SWEEP_LIMIT: f32 = 0.0;
/// The sign of the sweep and of the pitch (0x1402CD382..0x1402CD6C0):
/// `F = W * B * Rx(-2pi pitch)`, `B = Ry(angle)` for type 0 and
/// `Rz(-angle)` for type 1, all column-major and right-handed: the frame
/// is swept about its up axis, then pitched about the swept x by
/// `-2pi pitch`. So a positive sweep turns the forward axis toward +x and
/// a positive pitch turns it up.
pub const RADAR_SWEEP_SIGN: f32 = 1.0;
pub const RADAR_PITCH_SIGN: f32 = 1.0;
/// A monitor's pixels for each voxel of its screen: vt+712
/// `sub_140278330`, which the vehicle's init runs for every component
/// (0x1403CDD18), sets width = `(voxel_max.x - voxel_min.x + 1) << 5` and
/// height = `(voxel_max.z - voxel_min.z + 1) << 5` (0x140278380..
/// 0x1402783BC; `def+0xC0` / `+0xCC` are `<voxel_min>` / `<voxel_max>`,
/// `sub_14022AFB0`). A mirrored definition copy has them made again from
/// its voxels (`sub_140238870`, 0x1402388A8..0x140238A04), or all 0 when
/// none of its voxels is solid (0x140238B76).
pub const MONITOR_PIXELS_PER_VOXEL: i32 = 32;
/// What a lit monitor draws for each of its voxels a tick
/// (`sub_140278DB0`, 0x140278E10: `def+184`, the voxels' count, times 1e-4).
pub const MONITOR_DRAW: f32 = 0.000_099_999_997;
/// A camera's draw a tick (0x1402751B4), and again when its gimbal moved
/// more than 0.001 (0x140275CBE); what it needs to work (0x140275350).
pub const CAMERA_DRAW: f32 = 0.000_099_999_997;
pub const CAMERA_TURN_DRAW: f32 = 0.001;
pub const CAMERA_LEAST_POWER: f32 = 0.01;
/// What a manual gimbal's pitch input of 1 turns a camera by
/// (0x140275F7D); a gimbal moved by rates is held within no limit. The
/// stabiliser and the tracker are not worked.
pub const CAMERA_PITCH_LIMIT: f32 = 2.136_283_2;

/// Which radio: its vehicle's id and its place among the vehicle's radios.
pub type RadioKey = (u32, u32);

/// What a radio leaves on the board each tick (`R` = comp+2480).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RadioRecord {
    pub key: RadioKey,
    pub flags: u8,
    pub frequency: i32,
    /// `rx_range` (R+44).
    pub range: f32,
    /// The radio's power (R+48 = comp+0x908): its network's level less
    /// for EMP damage, 1 with infinite batteries (0x140346928..0x140346969).
    pub power: f32,
    pub position: [f64; 3],
    pub dish: V3,
    pub transmitting: bool,
    /// What its data input holds, as the links of this tick left it
    /// ([`super::Logic::fill_radios`]).
    pub data: Composite,
}

/// What a receiving radio got.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Heard {
    /// Whom it hears.
    pub from: RadioKey,
    /// The transmitter's data; `None` when one of the two has no data
    /// link, which leaves what the receiver gives as it was.
    pub data: Option<Composite>,
    pub strength: f32,
}

/// `f(y)` of 2.4: how thin the air is not.
fn air(y: f64) -> f32 {
    let y = y.min(40000.0) as f32;
    (1.0 - y * 2.241_379_3e-5).powf(5.359_502_3)
}

fn receives(r: &RadioRecord) -> bool {
    r.flags & REC_RECEIVES != 0 || !r.transmitting
}

fn sends(r: &RadioRecord) -> bool {
    r.flags & REC_SENDS != 0 || r.transmitting
}

/// How well `i` hears `j` (2.4); not more than 0 for not at all.
#[cfg(test)]
pub fn strength(i: &RadioRecord, j: &RadioRecord) -> f32 {
    strength_in((i, air(i.position[1])), (j, air(j.position[1])))
}

/// The same with the [`air`] at each.
fn strength_in((i, air_i): (&RadioRecord, f32), (j, air_j): (&RadioRecord, f32)) -> f32 {
    let d = [0, 1, 2].map(|k| j.position[k] - i.position[k]);
    let distance = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    let cone = |from: &RadioRecord, toward: [f64; 3]| -> f32 {
        if from.flags & REC_DISH == 0 {
            return 1.0;
        }
        if !DIRECTIONAL_DLC || distance <= 0.0 {
            return 0.0;
        }
        let u = toward.map(|v| (v / distance) as f32);
        ((dot(u, from.dish) - 0.998_75) * 800.0).clamp(0.0, 1.0)
    };
    let ci = cone(i, d);
    let cj = cone(j, d.map(|v| -v));
    let mut r = reach(air_i, air_j, i.range, j.range, i.power, j.power);
    let (low, high) = (i.position[1].min(j.position[1]) as f32, i.position[1].max(j.position[1]) as f32);
    let wet = ((0.0 - low) / (high - low).max(1.0)).clamp(0.0, 1.0);
    r += (r * 0.25 - r) * wet;
    if r > 0.0 {
        (1.0 - distance as f32 / r) * cj * ci
    } else {
        0.0
    }
}

/// How far apart two radios hear each other where it is dry.
fn reach(air_i: f32, air_j: f32, range_i: f32, range_j: f32, power_i: f32, power_j: f32) -> f32 {
    let a = (1.0 - (air_j * 0.5 + air_i)).clamp(0.0, 1.0);
    ((a * a * 128000.0 + range_j) + (a * a * 128000.0 + range_i)) * power_i * power_j
}

/// The room [`match_radios`] works in, kept from tick to tick.
#[derive(Debug, Default)]
pub struct Matching {
    airs: Vec<f32>,
    /// The transmitters of a frequency by what they send, video or data or
    /// both: a receiver hears those that differ from it in one at most.
    /// Their places in the run.
    senders: [Vec<u32>; 4],
    trees: [Vec<Node>; 4],
    /// How many pairs the last matching looked at.
    pub pairs: usize,
}

/// Transmitters near each other: the box they are in, the most that one of
/// them reaches with, and the first of them.
#[derive(Debug, Clone, Copy)]
struct Node {
    lo: [f64; 3],
    hi: [f64; 3],
    air: f32,
    range: f32,
    power: f32,
    first: u32,
}

/// From how many transmitters of a frequency on they are searched by where
/// they are, and how many a [`Node`] without halves has at most.
const SEARCHED: usize = 32;
const LEAF: usize = 8;

/// What each of these radios sends, as [`Matching::senders`] has them.
fn class(flags: u8) -> usize {
    usize::from(flags & REC_VIDEO != 0) | usize::from(flags & REC_DATA != 0) << 1
}

/// The nodes of these transmitters, `at` theirs, its halves at `2 at + 1`
/// and `2 at + 2`; the transmitters are put in the order of the halves.
fn grow(run: &[RadioRecord], airs: &[f32], senders: &mut [u32], nodes: &mut Vec<Node>, at: usize) {
    let mut node = Node { lo: [f64::MAX; 3], hi: [-f64::MAX; 3], air: f32::MAX, range: 0.0, power: 0.0, first: u32::MAX };
    for &s in senders.iter() {
        let r = &run[s as usize];
        for k in 0..3 {
            node.lo[k] = node.lo[k].min(r.position[k]);
            node.hi[k] = node.hi[k].max(r.position[k]);
        }
        node.air = node.air.min(airs[s as usize]);
        node.range = node.range.max(r.range);
        node.power = node.power.max(r.power);
        node.first = node.first.min(s);
    }
    if nodes.len() <= at {
        nodes.resize(at + 1, node);
    }
    nodes[at] = node;
    if senders.len() > LEAF {
        let wide = |k: usize| node.hi[k] - node.lo[k];
        let axis = (1..3).fold(0, |best, k| if wide(k) > wide(best) { k } else { best });
        let half = senders.len() / 2;
        senders.select_nth_unstable_by(half, |a, b| run[*a as usize].position[axis].total_cmp(&run[*b as usize].position[axis]).then(a.cmp(b)));
        let (left, right) = senders.split_at_mut(half);
        grow(run, airs, left, nodes, 2 * at + 1);
        grow(run, airs, right, nodes, 2 * at + 2);
    }
}

/// The search of [`match_radios`] for one receiver.
struct Search<'a> {
    run: &'a [RadioRecord],
    airs: &'a [f32],
    own: usize,
    /// The best so far: the first of the strongest.
    best: Option<(usize, f32)>,
    pairs: usize,
}

impl Search<'_> {
    fn look_at(&mut self, b: usize) {
        if b == self.own {
            return;
        }
        self.pairs += 1;
        let s = strength_in((&self.run[self.own], self.airs[self.own]), (&self.run[b], self.airs[b]));
        if self.betters(s, b) {
            self.best = Some((b, s));
        }
    }

    fn betters(&self, s: f32, b: usize) -> bool {
        s > 0.0 && self.best.map_or(true, |(at, best)| s > best || (s == best && b < at))
    }

    /// No transmitter of the node is heard better than this: every step of
    /// [`strength_in`] rounds the same way or not at all, and what it takes
    /// off for water and dishes only makes it less.
    fn at_most(&self, node: &Node) -> f32 {
        let i = &self.run[self.own];
        let d = [0, 1, 2].map(|k| (node.lo[k] - i.position[k]).max(i.position[k] - node.hi[k]).max(0.0));
        let distance = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        let r = reach(self.airs[self.own], node.air, i.range, node.range, i.power, node.power);
        if r > 0.0 {
            1.0 - distance as f32 / r
        } else {
            0.0
        }
    }

    fn look_in(&mut self, nodes: &[Node], senders: &[u32], at: usize) {
        if senders.len() <= LEAF {
            senders.iter().for_each(|b| self.look_at(*b as usize));
            return;
        }
        let half = senders.len() / 2;
        let halves = [(2 * at + 1, &senders[..half]), (2 * at + 2, &senders[half..])].map(|(at, senders)| (at, senders, self.at_most(&nodes[at])));
        let key = |(at, _, most): &(usize, &[u32], f32)| (*most, std::cmp::Reverse(nodes[*at].first));
        let second_first = key(&halves[1]) > key(&halves[0]);
        for k in if second_first { [1, 0] } else { [0, 1] } {
            let (at, senders, most) = halves[k];
            if self.betters(most, nodes[at].first as usize) {
                self.look_in(nodes, senders, at);
            }
        }
    }
}

/// The matching of 2.4 over one tick's records: each receiver gets the
/// best transmitter of its frequency, the first of equal ones. `records`
/// are sorted here (by frequency, then key); `heard` is cleared and filled,
/// sorted by key, for [`find`]. Allocates nothing once the lists have
/// grown. Of many transmitters only those are looked at that may be the
/// best: a build may have thousands.
pub fn match_radios(records: &mut [RadioRecord], heard: &mut Vec<(RadioKey, Heard)>, room: &mut Matching) {
    heard.clear();
    records.sort_unstable_by_key(|r| (r.frequency, r.key));
    let Matching { airs, senders, trees, pairs } = room;
    let mut start = 0;
    *pairs = 0;
    while start < records.len() {
        let frequency = records[start].frequency;
        let end = start + records[start..].iter().take_while(|r| r.frequency == frequency).count();
        let run = &records[start..end];
        start = end;
        senders.iter_mut().for_each(Vec::clear);
        run.iter().enumerate().filter(|(_, r)| sends(r)).for_each(|(b, r)| senders[class(r.flags)].push(b as u32));
        let count: usize = senders.iter().map(Vec::len).sum();
        if count == 0 {
            continue;
        }
        airs.clear();
        airs.extend(run.iter().map(|r| air(r.position[1])));
        // (No power is below nothing; were one, two of them would hear each
        // other, and what is said of a node would not hold.)
        let searched = count >= SEARCHED && run.iter().all(|r| !(r.power < 0.0));
        if searched {
            for (senders, nodes) in senders.iter_mut().zip(trees.iter_mut()) {
                // One without power or a place is heard by nobody.
                senders.retain(|b| run[*b as usize].power > 0.0 && run[*b as usize].position.iter().all(|x| x.is_finite()));
                nodes.clear();
                if !senders.is_empty() {
                    grow(run, airs, senders, nodes, 0);
                }
            }
        }
        for (a, i) in run.iter().enumerate() {
            if !receives(i) {
                continue;
            }
            let mut search = Search { run, airs, own: a, best: None, pairs: 0 };
            for of in (0..4).filter(|of| of ^ class(i.flags) != 3) {
                if !searched {
                    senders[of].iter().for_each(|b| search.look_at(*b as usize));
                } else if !senders[of].is_empty() && i.position.iter().all(|x| x.is_finite()) {
                    search.look_in(&trees[of], &senders[of], 0);
                }
            }
            *pairs += search.pairs;
            if let Some((b, s)) = search.best {
                let data = (i.flags & REC_DATA != 0 && run[b].flags & REC_DATA != 0).then_some(run[b].data);
                heard.push((i.key, Heard { from: run[b].key, data, strength: s }));
            }
        }
    }
    heard.sort_unstable_by_key(|(key, _)| *key);
}

/// What `heard` (of [`match_radios`]) has for a radio.
pub fn find(heard: &[(RadioKey, Heard)], key: RadioKey) -> Option<Heard> {
    heard.binary_search_by_key(&key, |(k, _)| *k).ok().map(|at| heard[at].1)
}

/// A radio (2).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Radio {
    pub index: u32,
    pub flags: u8,
    pub range: f32,
    /// Slots: data in and out, the number inputs, signal strength,
    /// transmit mode.
    pub data_in: u32,
    pub data_out: u32,
    pub numbers: [u32; 3],
    pub signal: u32,
    pub transmit: u32,
    /// A dish's pitch and yaw input: which of `numbers`.
    pub dish_inputs: [usize; 2],
    pub mount: Mount,
    pub pitch: f32,
    pub yaw: f32,
    pub frequency: i32,
    pub strength: f32,
    /// Its electric slot ([`NONE`] for none), and whether it transmitted
    /// the tick before (comp+0xA21, what its draw goes by).
    pub electric: u32,
    pub was_transmitting: bool,
    /// The power in its record (`comp+2528`).
    pub power: f32,
}

/// An advanced radar (3).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Radar {
    pub active: u32,
    pub data: u32,
    pub missile: u32,
    pub rotation: u32,
    pub gimbal: u32,
    pub mount: Mount,
    pub electric: u32,
    /// `radar_range` (def+11388), what it draws by.
    pub range: f32,
    pub radar_type: u32,
    pub speed: f32,
    pub fov: [f32; 2],
    pub reach: f32,
    pub interval: u32,
    pub mode: u32,
    pub limit: f32,
    pub sweep_speed: f32,
    pub pitch: f32,
    /// State: the scan counter, the sweep angle (radians) and way.
    pub counter: u32,
    pub angle: f32,
    pub clockwise: bool,
    /// The targets of the last scan: distance, azimuth, elevation, ticks
    /// since seen.
    pub found: [[f32; 4]; 8],
    pub count: u8,
    /// The missile's line of sight of the last scan, its rates and the
    /// commands.
    pub sight: Option<V3>,
    pub rates: [f32; 2],
    pub command: [f32; 2],
    /// A laser seeker's (type 2, [`super::seeker`]): its wavelength input,
    /// `is_infrared` (comp+1197), and on a tick it looks what its draw
    /// got and the wavelength asked for.
    pub wavelength: u32,
    pub infrared: bool,
    pub scan: Option<(f32, i32)>,
}

/// A monitor (4.1).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Monitor {
    pub touch: u32,
    pub power: u32,
    pub size: [i32; 2],
    /// The screen's half extent in metres less the inset, and its middle,
    /// on the component's x and z.
    pub half: [f32; 2],
    pub middle: [f32; 2],
    pub touches: [([i32; 2], bool); 2],
    pub electric: u32,
    /// How many voxels its definition has (`def+184`).
    pub voxels: u32,
}

/// A camera (5).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Camera {
    pub bools: u32,
    pub numbers: u32,
    pub distance: u32,
    pub out: u32,
    pub mount: Mount,
    pub gimbal: bool,
    pub laser: bool,
    pub rated: bool,
    pub infrared: bool,
    pub yaw: f32,
    pub pitch: f32,
    pub electric: u32,
    /// `constraint_pos_child` as the document states it (def+0x31C of the
    /// definition copy times the mirror signs: the copy's own was
    /// mirrored, `sub_1402380A0`).
    pub child: V3,
    /// Where its ray last met something (comp+1736), kept between ticks.
    pub point: [f64; 3],
    /// What a gimbal by rates keeps (`sub_140275100`): the direction in
    /// the world a stabilised one looks along (comp+1680, where it looked
    /// when it was last not stabilised or last moved by a rate), and the
    /// point a tracking one looks at (comp+1704, its ray's last point at
    /// that moment).
    pub look: [f64; 3],
    pub target: [f64; 3],
    /// One that pivots (definition flag 0x40000) with a node for its
    /// composite input: where it points is that input's first two numbers
    /// (`sub_140275100` 0x140275C43 tests the slot's `+16`, comp+1264,
    /// which the bind `sub_140274A40` 0x140274BD7 sets to the definition's
    /// 0th composite input node, `sub_1402368E0`: whether the node exists,
    /// not whether something is linked to it).
    pub pivots: bool,
    /// The body of the vehicle's document it is on: its ray passes that
    /// one and no other of the vehicle's (0x1402C99E0, `a5`).
    pub on: u32,
}

/// A flare launcher's `muzzle_velocity` when its component states none
/// (class map of `sub_140350F60`: 75.0).
pub const FLARE_MUZZLE_VELOCITY: f32 = 75.0;

/// What a flare launcher's tick hands the host's own request queue when
/// it launches (`sub_140351230`): its properties and where it sits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlareLaunch {
    /// `+416` `flare_type`, `+420` `flare_color`, `+428` `muzzle_velocity`.
    pub flare_type: u32,
    pub flare_color: u32,
    pub muzzle_velocity: f32,
    pub mount: Mount,
}

impl FlareLaunch {
    /// The body of request 87 `launch_flare` the host's copy of the
    /// launcher makes the tick its input first goes on (0x14035129A..
    /// 0x14035176B, only on the host, `byte_140AB0E39`): put on the host's
    /// own request queue (`a23+832`), so the server takes it as any peer's
    /// request 87 (object 63 / 62 / 68 and event 146).
    ///
    /// * `+16` the voxel one along the component's y axis
    ///   (`vp + s_y * R[3..6]`, `comp+60..+68`) as a point of the body;
    /// * `+40` its velocity: `(0, s_y * muzzle_velocity, 0)` turned by the
    ///   component and the body, plus the body's linear velocity and its
    ///   spin across the point (`rigid+152`, `+164`);
    /// * `+52` the muzzle velocity, `+56` the colour (`flare_color` 1:
    ///   -14663425, 2: -14614720, any other -8328961, as `i32`), `+60` the
    ///   word 1 (a launcher's),
    ///   `+62` smoke (type 1 or 3), `+63` parachute (type 2 or 3), `+64`
    ///   infrared (colour 3), `+65` type 4.
    pub fn request(&self, frame: &BodyFrame) -> [u8; 50] {
        let m = &self.mount;
        let s = m.signs();
        let local = add(m.position, m.turn(mirrored([0.0, 0.25, 0.0], s)));
        let rel = frame.turn(local);
        let at = frame.point(rel);
        let out = frame.turn(m.turn([s[0] * 0.0, s[1] * self.muzzle_velocity, s[2] * 0.0]));
        let velocity = add(out, frame.velocity_at(rel));
        let colour: i32 = match self.flare_color {
            1 => -14_663_425,
            2 => -14_614_720,
            _ => -8_328_961,
        };
        let t = self.flare_type;
        let mut body = [0u8; 50];
        for (k, v) in at.iter().enumerate() {
            body[k * 8..k * 8 + 8].copy_from_slice(&v.to_le_bytes());
        }
        for (k, v) in velocity.iter().enumerate() {
            body[24 + k * 4..28 + k * 4].copy_from_slice(&v.to_le_bytes());
        }
        body[36..40].copy_from_slice(&self.muzzle_velocity.to_le_bytes());
        body[40..44].copy_from_slice(&colour.to_le_bytes());
        body[44..46].copy_from_slice(&1u16.to_le_bytes());
        body[46] = u8::from((t.wrapping_sub(1) & 0xFFFF_FFFD) == 0);
        body[47] = u8::from(t.wrapping_sub(2) <= 1);
        body[48] = u8::from(self.flare_color == 3);
        body[49] = u8::from(t == 4);
        body
    }
}

/// One of this module's parts.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Signal {
    Radio(Radio),
    Radar(Radar),
    Monitor(Monitor),
    Camera(Camera),
    /// `Occupied`, and who looks through it (`comp+1040`: set by event 18
    /// `sub_1405F66E0`, cleared by event 19 `sub_1405F69A0`).
    Scope { occupied: u32, by: Option<u32> },
    /// In, out; launched, armed (6); what the host's launch makes.
    Flare { input: u32, output: u32, launched: bool, armed: bool, launch: FlareLaunch },
    /// Its inputs only.
    Tool,
}

impl Signal {
    /// A part of a class of this module. `places` are its slots' places
    /// in the order of [`slots`], `bound` whether each has a node;
    /// `radios` how many radios the vehicle has before this one.
    pub fn new(definition: &ComponentDefinition, mount: Mount, places: &[u32], bound: &[bool], settings: Option<&SignalSettings>, radios: u32) -> Option<Signal> {
        let flags = definition.flags;
        let a = &definition.signal;
        Some(match definition.class {
            CLASS_RADIO => {
                let mut rec = 1u8;
                for (bit, to) in [(RADIO_SENDS, REC_SENDS), (RADIO_RECEIVES, REC_RECEIVES), (RADIO_VIDEO, REC_VIDEO), (RADIO_DATA, REC_DATA), (RADIO_DISH, REC_DISH)] {
                    if flags & bit != 0 {
                        rec |= to;
                    }
                }
                let f = usize::from(flags & RADIO_SENDS != 0);
                Signal::Radio(Radio {
                    index: radios,
                    flags: rec,
                    range: a.rx_range,
                    data_in: places[0],
                    data_out: places[1],
                    numbers: [places[2], places[3], places[4]],
                    signal: places[5],
                    transmit: places[6],
                    dish_inputs: [(f + 1).min(2), (f + 2).min(2)],
                    mount,
                    pitch: 0.0,
                    yaw: 0.0,
                    frequency: 0,
                    strength: 0.0,
                    electric: NONE,
                    was_transmitting: false,
                    power: 0.0,
                })
            }
            CLASS_RADAR => {
                let s = settings.copied().unwrap_or_default();
                let fov = [s.fov_x.unwrap_or(DEFAULT_FOV), s.fov_y.unwrap_or(DEFAULT_FOV)];
                // `sub_1402CAB30`: each product rounded to `float`, the
                // tick count `(int)floorf((float)(R / 2000.0) + 0.5)`,
                // at least 1 (a count past `int` is INT_MIN, so 1).
                let reach = ((f64::from((f64::from(definition.radar_range) * 0.02) as f32) * 0.02) as f32) / (fov[1] * fov[0]);
                let count = ((f64::from(reach) / 2000.0) as f32 + 0.5).floor();
                let interval = if count.is_finite() && count < 2_147_483_648.0 && count >= 1.0 { count } else { 1.0 };
                Signal::Radar(Radar {
                    active: places[0],
                    data: places[1],
                    missile: places[2],
                    rotation: places[3],
                    gimbal: places[4],
                    mount,
                    electric: NONE,
                    range: definition.radar_range,
                    radar_type: a.radar_type,
                    speed: a.radar_speed,
                    fov,
                    reach,
                    interval: interval as u32,
                    mode: s.sweep_mode.unwrap_or(1),
                    limit: s.sweep_limit.unwrap_or(DEFAULT_SWEEP_LIMIT),
                    sweep_speed: s.sweep_speed.unwrap_or(DEFAULT_SWEEP_SPEED),
                    pitch: s.pitch.unwrap_or(0.0),
                    counter: 0,
                    angle: 0.0,
                    clockwise: false,
                    found: [[0.0; 4]; 8],
                    count: 0,
                    sight: None,
                    rates: [0.0; 2],
                    command: [0.0; 2],
                    wavelength: places[5],
                    infrared: s.is_infrared,
                    scan: None,
                })
            }
            CLASS_MONITOR => {
                let (low, high) = monitor_bounds(definition, mount.mirror != 0);
                let extent = [high[0] - low[0] + 1, high[2] - low[2] + 1];
                Signal::Monitor(Monitor {
                    touch: places[0],
                    power: places[1],
                    size: extent.map(|e| e * MONITOR_PIXELS_PER_VOXEL),
                    half: extent.map(|e| e as f32 * 0.5 * 0.25 - a.monitor_inset),
                    middle: [(low[0] + high[0]) as f32 * 0.125, (low[2] + high[2]) as f32 * 0.125],
                    touches: [([0; 2], false); 2],
                    electric: NONE,
                    voxels: definition.voxels.len() as u32,
                })
            }
            CLASS_CAMERA => Signal::Camera(Camera {
                bools: places[0],
                numbers: places[4],
                distance: places[9],
                out: places[10],
                mount,
                gimbal: flags & CAMERA_GIMBAL != 0,
                laser: flags & CAMERA_LASER != 0,
                rated: bound[10],
                infrared: settings.is_some_and(|s| s.ir_laser),
                yaw: 0.0,
                pitch: 0.0,
                electric: NONE,
                child: definition.drive.constraint_pos_child,
                point: [0.0; 3],
                look: [0.0; 3],
                target: [0.0; 3],
                pivots: flags & CAMERA_PIVOT != 0 && bound[8],
                on: 0,
            }),
            CLASS_SCOPE => Signal::Scope { occupied: places[0], by: None },
            CLASS_FLARE => Signal::Flare {
                input: places[0],
                output: places[1],
                launched: settings.is_some_and(|s| s.is_launched),
                armed: false,
                launch: FlareLaunch {
                    flare_type: settings.and_then(|s| s.flare_type).unwrap_or(0),
                    flare_color: settings.and_then(|s| s.flare_color).unwrap_or(0),
                    muzzle_velocity: settings.and_then(|s| s.muzzle_velocity).unwrap_or(FLARE_MUZZLE_VELOCITY),
                    mount,
                },
            },
            CLASS_TOOL => Signal::Tool,
            _ => return None,
        })
    }

    /// Gives it its electric slot (its first electric node's).
    pub fn wire(&mut self, electric: u32) {
        match self {
            Signal::Radio(r) => r.electric = electric,
            Signal::Radar(r) => r.electric = electric,
            Signal::Monitor(m) => m.electric = electric,
            Signal::Camera(c) => c.electric = electric,
            _ => {}
        }
    }

    /// Whether its own tick draws electricity, a vehicle at rest too.
    pub fn draws(&self) -> bool {
        matches!(self, Signal::Radio(_) | Signal::Radar(_) | Signal::Monitor(_) | Signal::Camera(_))
    }

    /// Whether it asks the world anything: it wants the body's frame
    /// every tick.
    pub fn looks(&self) -> bool {
        // A flare launcher launches from where its body is (on the host).
        matches!(self, Signal::Radio(_) | Signal::Radar(_) | Signal::Camera(_) | Signal::Flare { .. })
    }

    /// Whether this tick will launch: a flare launcher whose input is on
    /// and that has not launched (`+352 && !+424`, 0x140351275).
    pub fn launches(&self, bools: &[bool]) -> Option<FlareLaunch> {
        match self {
            Signal::Flare { input, launched: false, launch, .. } if bools.get(*input as usize).copied().unwrap_or(false) => Some(*launch),
            _ => None,
        }
    }

    /// A radio takes what the matching of this tick found for it, by its
    /// vehicle's id.
    pub(super) fn hear(&mut self, vehicle: u32, heard: &[(RadioKey, Heard)], numbers: &mut [f32], composites: &mut [Composite]) -> bool {
        match self {
            Signal::Radio(r) => r.hear(find(heard, (vehicle, r.index)), numbers, composites),
            _ => false,
        }
    }

    /// One tick. `damaged`: its component's damage is not 0, which stops
    /// a radar, a camera and a radio's dish; no other of these looks at
    /// it. Returns whether a value it gives changed.
    pub fn tick(&mut self, bools: &mut [bool], numbers: &mut [f32], composites: &mut [Composite], place: Option<(&BodyFrame, &dyn Sensing)>, power: &mut Grid, damaged: bool) -> bool {
        match self {
            Signal::Radio(r) => r.tick(bools, numbers, composites, place, power, damaged),
            Signal::Radar(r) => r.tick(bools, numbers, composites, place, power, damaged),
            Signal::Monitor(m) => {
                let mut c = Composite::default();
                if bools[m.power as usize] {
                    power.consume(m.electric, m.voxels as f32 * MONITOR_DRAW);
                    c.numbers[0] = m.size[0] as f32;
                    c.numbers[1] = m.size[1] as f32;
                    for (k, (at, pressed)) in m.touches.iter().enumerate() {
                        c.bools |= u32::from(*pressed) << k;
                        c.numbers[2 + 2 * k] = at[0] as f32;
                        c.numbers[3 + 2 * k] = at[1] as f32;
                    }
                }
                let out = &mut composites[m.touch as usize];
                let changed = *out != c;
                *out = c;
                changed
            }
            // Damaged, its composite is cleared, all of it, and it does
            // nothing else (`sub_1402C99E0`, lines 184..205): the distance
            // it gives stays, no laser spot is left.
            Signal::Camera(c) if damaged => {
                let out = &mut composites[c.out as usize];
                std::mem::take(out) != Composite::default()
            }
            Signal::Camera(c) => c.tick(bools, numbers, composites, place, power),
            // `Occupied = comp+1040 != 0` (`sub_14036E200`).
            Signal::Scope { occupied, by } => {
                let on = by.is_some();
                on != std::mem::replace(&mut bools[*occupied as usize], on)
            }
            // 6: the second press goes on to the next launcher.
            Signal::Flare { input, output, launched, armed, .. } => {
                let on = bools[*input as usize];
                if !on && *launched {
                    *armed = true;
                }
                let out = *armed && on;
                if on && !*launched {
                    *launched = true;
                }
                std::mem::replace(&mut bools[*output as usize], out) != out
            }
            Signal::Tool => false,
        }
    }

    /// A press on a monitor (4.2): `point` in the component's own metres.
    /// Returns whether it takes presses.
    pub fn press(&mut self, point: [f32; 3], pressed: bool, release_all: bool) -> bool {
        let Signal::Monitor(m) = self else { return false };
        if release_all {
            for t in &mut m.touches {
                t.1 = false;
            }
            return true;
        }
        let x = (((point[0] - m.middle[0]) / m.half[0]) * 0.5 + 0.5) * m.size[0] as f32;
        let y = (0.5 - ((point[2] - m.middle[1]) / m.half[1]) * 0.5) * m.size[1] as f32;
        let at = [x as i32, y as i32];
        if !(at[0] >= 0 && at[1] >= 0 && at[0] <= m.size[0] && at[1] <= m.size[1]) {
            return false;
        }
        if let Some(t) = m.touches.iter_mut().find(|t| t.0 == at) {
            t.1 = pressed;
        } else if pressed {
            if let Some(t) = m.touches.iter_mut().find(|t| !t.1) {
                *t = (at, true);
            }
        }
        true
    }
}

/// Where a dish of `pitch` and `yaw` (turns) points, in its component
/// ([`DISH_AXIS`]).
fn dish_axis(pitch: f32, yaw: f32) -> V3 {
    turned(turned(DISH_AXIS, [0.0, 0.0, 1.0], pitch * TURN), [0.0, 1.0, 0.0], yaw * TURN)
}

/// A direction of a gimballed camera, in its component: `F = W * M_def *
/// Ry(sx sz yaw) * Rx(sy sz pitch)` (`sub_140275100`, 0x140275382..
/// 0x1402756AA; `s` the signs of the definition's mirroring): pitched
/// about its x first, then yawed about its y. `M_def` (def+0x780) is
/// `diag(sx, sy, sz, 1)`: the constructor `sub_140229980` makes it the
/// identity (0x140229D82..0x140229DCA) and `sub_1402305F0` puts the
/// mirror signs on its diagonal (0x140230C70..0x140230CA4); it is applied
/// by [`mirrored`].
fn camera_turn(v: V3, yaw: f32, pitch: f32, s: V3) -> V3 {
    turned(turned(v, [1.0, 0.0, 0.0], pitch * s[1] * s[2]), [0.0, 1.0, 0.0], yaw * s[0] * s[2])
}

/// A direction of a component's definition with its mirroring: `diag(s)
/// * v` (`sub_1400CDAE0(comp+0x30, diag(s))` of the radio and the radar,
/// `M_def` of the camera and the distance sensors).
pub(super) fn mirrored(v: V3, s: V3) -> V3 {
    [v[0] * s[0], v[1] * s[1], v[2] * s[2]]
}

/// Where a component is in the world and its axes with its mirroring:
/// the frame `X * [C * diag(s) | p]` the radio (`sub_140346850`,
/// 0x140346AE8..0x140346B35) and the advanced radar (`sub_1402CCBE0`,
/// 0x1402CCECA..0x1402CCF5B) build.
pub(super) fn place(mount: &Mount, frame: &BodyFrame) -> ([f64; 3], [V3; 3]) {
    let at = frame.point(frame.turn(mount.position));
    let s = mount.signs();
    (at, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|a| frame.turn(mount.turn(mirrored(a, s)))))
}

/// A monitor's `<voxel_min>` and `<voxel_max>` (see
/// [`MONITOR_PIXELS_PER_VOXEL`]): as the document states them, or for a
/// mirrored copy as `sub_140238870` makes them again from the mirrored
/// voxels (their extent is the same as unmirrored), all 0 when no voxel
/// is solid.
fn monitor_bounds(definition: &ComponentDefinition, mirror: bool) -> ([i32; 3], [i32; 3]) {
    if !mirror {
        return (definition.signal.voxel_min, definition.signal.voxel_max);
    }
    if !definition.voxels.iter().any(|v| v.is_solid()) {
        return ([0; 3], [0; 3]);
    }
    let (mut low, mut high) = ([256; 3], [-256; 3]);
    for v in &definition.voxels {
        for k in 0..3 {
            low[k] = low[k].min(v.position[k]);
            high[k] = high[k].max(v.position[k]);
        }
    }
    (low, high)
}

impl Radio {
    /// 2.3. What it hears it is given later ([`Radio::hear`]). A damaged
    /// radio draws nothing for its range and its dish stands (its power
    /// `comp+2312` is 0), but the power in its record (`comp+2528`), which
    /// the matching goes by, is only written while it is whole
    /// (`sub_14039A8A0`, lines 92..111): it goes on hearing and sending
    /// with the last it had. The original's, kept.
    fn tick(&mut self, bools: &mut [bool], numbers: &mut [f32], composites: &mut [Composite], place_in: Option<(&BodyFrame, &dyn Sensing)>, power: &mut Grid, damaged: bool) -> bool {
        // 0x1403468DC..0x140346969: it draws by its range, four times as
        // much the tick after it transmitted; its power is what its
        // network held (1 with infinite batteries).
        let mut level = 0.0;
        if !damaged {
            let draw = if self.was_transmitting { 4.0f32 } else { 1.0 };
            power.consume(self.electric, draw * 0.000_099_999_997 * self.range / 10000.0);
            level = power.held_level(self.electric);
            self.power = level;
        }
        let n = |k: usize| numbers[self.numbers[k] as usize];
        let frequency = (n(0) + 0.5).floor();
        self.frequency = if frequency.is_finite() { frequency as i32 } else { 0 };
        let transmitting = bools[self.transmit as usize];
        if self.flags & REC_DISH != 0 {
            let [p, y] = self.dish_inputs.map(n);
            // `maxss` then `minss` (0x140346C74..0x140346D20): a target
            // that is no number pulls the dish down at full step. Each
            // step draws its size and is scaled by the power
            // (0x140346CA6..0x140346CE8), the pitch's first.
            let yaw_step = (y - self.yaw).max(-0.005).min(0.005);
            let pitch_step = (0.1 * p - self.pitch).max(-0.001).min(0.001);
            power.consume(self.electric, pitch_step.abs());
            power.consume(self.electric, yaw_step.abs());
            self.yaw += yaw_step * level;
            self.pitch = (pitch_step * level + self.pitch).max(-0.1).min(0.1);
        }
        if let Some((frame, world)) = place_in {
            let (at, _) = place(&self.mount, frame);
            // `unit(X * C * diag(s) * Ry * Rz * (0, 1, 0))`.
            let along = mirrored(dish_axis(self.pitch, self.yaw), self.mount.signs());
            let dish = frame.turn(self.mount.turn(along));
            let key = (world.vehicle(), self.index);
            let record = RadioRecord { key, flags: self.flags, frequency: self.frequency, range: self.range, power: self.power, position: at, dish, transmitting, data: composites[self.data_in as usize] };
            world.put_radio(record);
        }
        // 0x140346F3F..0x140346F4E.
        self.was_transmitting = transmitting;
        false
    }

    /// What the matching found for it (2.4, 0x1404AD7C0), straight into its
    /// outputs, from where next tick's links take it. A radio that only
    /// sends hears nothing.
    fn hear(&mut self, heard: Option<Heard>, numbers: &mut [f32], composites: &mut [Composite]) -> bool {
        let heard = heard.filter(|_| self.flags & REC_RECEIVES != 0 || !self.was_transmitting);
        let (data, strength) = heard.map_or((Some(Composite::default()), 0.0), |h| (h.data, h.strength));
        let mut changed = false;
        if let Some(data) = data.filter(|_| self.flags & REC_DATA != 0) {
            let out = &mut composites[self.data_out as usize];
            changed |= *out != data;
            *out = data;
        }
        self.strength = strength;
        changed |= numbers[self.signal as usize] != strength;
        numbers[self.signal as usize] = strength;
        changed
    }
}

impl Radar {
    /// 3.3. A damaged one is switched off (`sub_140320DF0`, line 397).
    fn tick(&mut self, bools: &mut [bool], numbers: &mut [f32], composites: &mut [Composite], place_in: Option<(&BodyFrame, &dyn Sensing)>, power: &mut Grid, damaged: bool) -> bool {
        // The laser seeker works in step C ([`super::seeker`]; 0x140320DF0
        // returns at once for it).
        if self.radar_type == 2 {
            return false;
        }
        // 0x1402CCC8C..0x1402CCD2B: a radar whose network holds nothing
        // works as one switched off; one that works draws by its range.
        let held = power.held_level(self.electric);
        let active = !damaged && bools[self.active as usize] && held != 0.0;
        if active {
            power.consume(self.electric, self.range * 0.009_999_999_8 / 100_000.0);
        }
        self.work(active, composites[self.gimbal as usize], place_in);
        self.give(numbers, composites)
    }

    /// Its outputs of a tick, whatever its type.
    pub(super) fn give(&mut self, numbers: &mut [f32], composites: &mut [Composite]) -> bool {
        let before = (composites[self.data as usize], composites[self.missile as usize], numbers[self.rotation as usize]);
        // Every tick, each target with fresh noise from the C runtime's
        // `rand()`: the distance times U(1 - n_d, 1 + n_d), then the
        // azimuth and the elevation plus U(-n_a, n_a) each, in that order;
        // what was found stays clean (the output loop at the end of
        // `sub_1402CCBE0`: `(float)(rand() & 0x7FFF) / 32767.0`).
        let game = crate::constants::get();
        let (nd, na) = (game.radar_distance_noise, game.radar_noise);
        let (low, wide) = (1.0 - nd, (nd + 1.0) - (1.0 - nd));
        let (least, span) = (-na, na - (-na));
        let unit = || (f64::from((crate::fish::crt_rand() & 0x7FFF) as f32) / 32767.0) as f32;
        let mut data = Composite::default();
        for k in 0..self.count as usize {
            data.bools |= 1 << k;
            let [d, azimuth, elevation, age] = self.found[k];
            let d = (unit() * wide + low) * d;
            let azimuth = (unit() * span + least) + azimuth;
            let elevation = (unit() * span + least) + elevation;
            data.numbers[4 * k..4 * k + 4].copy_from_slice(&[d, azimuth, elevation, age]);
            self.found[k][3] += 1.0;
        }
        let mut missile = Composite::default();
        missile.numbers[0] = self.command[0];
        missile.numbers[1] = self.command[1];
        composites[self.data as usize] = data;
        composites[self.missile as usize] = missile;
        numbers[self.rotation as usize] = self.angle / TURN;
        before != (composites[self.data as usize], composites[self.missile as usize], numbers[self.rotation as usize])
    }

    pub(super) fn clear(&mut self) {
        self.count = 0;
        self.sight = None;
        self.rates = [0.0; 2];
        self.command = [0.0; 2];
    }

    fn work(&mut self, active: bool, gimbal: Composite, place_in: Option<(&BodyFrame, &dyn Sensing)>) {
        let Some((frame, world)) = place_in.filter(|_| active) else {
            self.clear();
            return;
        };
        let v = self.speed * self.sweep_speed;
        match self.mode {
            1 => self.angle += v,
            2 => self.angle -= v,
            3 => {
                self.angle += if self.clockwise { v } else { -v };
                if self.angle.abs() > self.limit * TURN {
                    self.clockwise = !self.clockwise;
                }
            }
            4 => {
                self.angle = gimbal.numbers[0] * TURN;
                // `maxss` / `minss` (0x1402CCD99): no number reads -0.125.
                self.pitch = gimbal.numbers[1].max(-0.125).min(0.125);
            }
            _ => {}
        }
        self.counter += 1;
        if self.counter < self.interval {
            return;
        }
        self.counter = 0;
        self.count = 0;
        let (apex, [x, y, z]) = place(&self.mount, frame);
        let water = world.water_height(apex[0], apex[2]);
        if (2.0 * (0.25 - (apex[1] - water))).clamp(0.0, 1.0) >= 0.6 {
            self.clear();
            return;
        }
        // The axes the angles are read against, and the looking frame.
        let (forward, up) = if self.radar_type == 1 { (y, scale(z, -1.0)) } else { (z, y) };
        let sweep = RADAR_SWEEP_SIGN * self.angle;
        let look_side = turned(x, up, sweep);
        let look = turned(forward, up, sweep);
        let pitch = RADAR_PITCH_SIGN * self.pitch * TURN;
        let look_up = turned(up, look_side, -pitch);
        let look = turned(look, look_side, -pitch);
        let planes = frustum(look_side, look_up, look, self.fov, self.reach);
        let reach = self.reach;
        let own = world.vehicle();
        let targets = world.targets();
        // `sub_140722490` over the scene's lists: a body with mass, not of
        // the radar's own vehicle, in front of all five planes and within
        // the reach, whose score passes.
        let score = |t: &super::sensor::Target| -> Option<f32> {
            if (own != 0 && t.vehicle == own) || !(t.mass > 0.0) {
                return None;
            }
            let p = [0, 1, 2].map(|k| t.centre[k] - apex[k]);
            if !planes.iter().all(|(n, d)| n[0] * p[0] + n[1] * p[1] + n[2] * p[2] > *d) {
                return None;
            }
            let squared = p[0] * p[0] + p[1] * p[1] + p[2] * p[2];
            if !(squared <= f64::from(reach * reach)) {
                return None;
            }
            let s = (f64::from(((f64::from(reach) / 10000.0) as f32) * t.mass) / squared.sqrt()) as f32;
            (s > 0.025).then_some(s)
        };
        let mut candidates: Vec<(f32, super::sensor::Target)> = targets.iter().filter_map(|t| score(t).map(|s| (s, *t))).collect();
        // Then the chaff clouds (the manager's list `+248`, read right
        // after the six `sub_140722490` calls): one of strength above 0 in
        // front of all five
        // planes - no test of the reach - scores `(reach / 10000) * 1e7 /
        // d` whatever its strength, `(float)(r * 10000000.0) / d` as the
        // original rounds it, and is a candidate above 0.025.
        let unit = (f64::from(reach) / 10000.0) as f32;
        for cloud in world.chaff() {
            if !(cloud.left > 0.0) {
                continue;
            }
            let p = [0, 1, 2].map(|k| cloud.position[k] - apex[k]);
            if !planes.iter().all(|(n, d)| n[0] * p[0] + n[1] * p[1] + n[2] * p[2] > *d) {
                continue;
            }
            let distance = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
            let s = (f64::from((f64::from(unit) * 10_000_000.0) as f32) / distance) as f32;
            if s > 0.025 {
                candidates.push((s, super::sensor::Target::chaff(cloud.position)));
            }
        }
        // And the vehicles that are not loaded (the manager's list
        // `+744`), the same way: no test of the reach nor of whose they
        // are, and from then on a thing like a cloud, 5 m high and hidden
        // by any hit but the radar's own vehicle.
        for far in world.unloaded() {
            let p = [0, 1, 2].map(|k| far.at[k] - apex[k]);
            if !planes.iter().all(|(n, d)| n[0] * p[0] + n[1] * p[1] + n[2] * p[2] > *d) {
                continue;
            }
            let distance = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
            let s = (f64::from(unit * far.size) / distance) as f32;
            if s > 0.025 {
                candidates.push((s, super::sensor::Target::chaff(far.at)));
            }
        }
        // Strongest first, ties in the lists' order (the gnome sort swaps
        // only a weaker before a stronger), then each in turn until eight
        // are taken: no cap on the rays. A cloud outscores any body a
        // radar sees (1e7 against a mass), so a missile's radar takes the
        // nearest cloud in view first.
        candidates.sort_by(|a, b| b.0.total_cmp(&a.0));
        let mut first: Option<V3> = None;
        for (_, target) in &candidates {
            if self.count >= 8 {
                break;
            }
            if !target.over {
                continue;
            }
            if !world.sees(apex, target, super::sensor::Sight::ADVANCED) {
                continue;
            }
            let d = [0, 1, 2].map(|k| target.centre[k] - apex[k]);
            let distance = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            let u = d.map(|v| (v / distance) as f32);
            let (azimuth, elevation) = angles(u, x, forward, up);
            self.found[self.count as usize] = [clean(distance as f32), azimuth, elevation, 0.0];
            self.count += 1;
            first.get_or_insert(u);
            // A body of a vehicle: its radar detectors are told
            // (`sub_14015D0E0` to every peer for an owner of kind 1).
            if target.vehicle != 0 {
                world.radar_contact(target.vehicle);
            }
        }
        self.guide(first, x, forward, up);
    }

    /// Guidance from the first target's line of sight.
    pub(super) fn guide(&mut self, first: Option<V3>, x: V3, forward: V3, up: V3) {
        let rates_before = self.rates;
        self.rates = [0.0; 2];
        self.command = [0.0; 2];
        if let Some(u) = first {
            if let Some(old) = self.sight {
                let (az0, el0) = angles(old, x, forward, up);
                let (az, el) = angles(u, x, forward, up);
                self.rates = [az - az0, el - el0];
                for k in 0..2 {
                    self.command[k] = (self.rates[k] * 10000.0 - (self.rates[k] - rates_before[k]) * 1000.0).clamp(-1.0, 1.0);
                }
            }
        }
        self.sight = first;
    }
}

/// The five planes of an advanced radar's view (`sub_1402CCBE0`, built
/// from the swept and pitched frame before `sub_140722490` is called):
/// each a normal (`f32`, as stored) and an offset, both against the apex;
/// a point is in front of a plane when `n . p > d`. First the far plane at
/// the reach, then two upright planes at `+-m_fov_y * pi` to the side and
/// two at `+-m_fov_x * pi` up and down: the code bounds the sideways
/// angle by `m_fov_y` (comp+1052) and the up and down one by `m_fov_x`
/// (comp+1048), whatever their names say, for both radar types. As planes
/// and not as angles: a half angle past a quarter turn narrows the view
/// again, as the original's does.
fn frustum(side: V3, up: V3, forward: V3, fov: [f32; 2], reach: f32) -> [([f64; 3], f64); 5] {
    let plane = |a: V3, ka: f32, b: V3, kb: f32| -> [f64; 3] {
        [0, 1, 2].map(|i| f64::from((f64::from(a[i]) * f64::from(ka) + f64::from(b[i]) * f64::from(kb)) as f32))
    };
    let half = |f: f32| (f * 0.5 + f * 0.5) * std::f32::consts::PI;
    let (hy, hx) = (half(fov[1]), half(fov[0]));
    let (cy, sy, cx, sx) = (hy.cos(), hy.sin(), hx.cos(), hx.sin());
    let far = forward.map(|v| f64::from(-v));
    let r = f64::from(reach);
    let far_d = (0..3).map(|i| f64::from(forward[i]) * r * far[i]).sum();
    [
        (far, far_d),
        (plane(side, cy, forward, sy), 0.0),
        (plane(side, -cy, forward, sy), 0.0),
        (plane(up, -cx, forward, sx), 0.0),
        (plane(up, cx, forward, sx), 0.0),
    ]
}

/// Azimuth (toward +x positive) and elevation of a direction, in turns,
/// against a component's axes (3.3). The azimuth is the angle that turns
/// forward onto the direction (v1.15.33 `sub_1400D8B70`, called so by
/// `sub_140320DF0` and `sub_140323A70`): an arc cosine, whose first step
/// from 0 is 5.5e-5 turns. A missile's command is its change times 10000,
/// so the steps are felt. Straight up or down it is that of (1, 0).
pub(super) fn angles(u: V3, x: V3, forward: V3, up: V3) -> (f32, f32) {
    let (a, b) = (dot(u, x), dot(u, forward));
    let l = (a * a + b * b).sqrt();
    let flat = if l <= 0.0 { [1.0, 0.0] } else { [a / l, b / l] };
    (clean(-angle_onto([0.0, 1.0], flat) / TURN), clean(0.25 - dot(u, up).clamp(-1.0, 1.0).acos() / TURN))
}

/// `sub_1400C90B0`: of length one; (1, 0, 0) when it has none.
fn unit(v: [f64; 3]) -> [f64; 3] {
    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if l <= 0.0 {
        [1.0, 0.0, 0.0]
    } else {
        [v[0] / l, v[1] / l, v[2] / l]
    }
}

/// The direction a gimbal is turned towards (`sub_140275100`,
/// 0x1402758F4..0x1402759D5): of length one when its length is above 0,
/// else (1, 0, 0) - no number too.
fn unit_or_x(v: [f64; 3]) -> [f64; 3] {
    let l = (v[1] * v[1] + v[0] * v[0] + v[2] * v[2]).sqrt();
    if l > 0.0 {
        [v[0] / l, v[1] / l, v[2] / l]
    } else {
        [1.0, 0.0, 0.0]
    }
}

/// `sub_1400C83C0` (v1.15.33 `sub_1400D8B70`): the angle that turns `a`
/// onto `b` (both of length one): the angle between them, with the sign
/// whose turn of `a` comes nearer `b` (the negative one when both come as
/// near).
fn angle_onto(a: [f32; 2], b: [f32; 2]) -> f32 {
    let d = a[1] * b[1] + a[0] * b[0];
    let d = if d > -1.0 {
        if d >= 1.0 {
            1.0
        } else {
            d
        }
    } else {
        -1.0
    };
    let t = d.acos();
    let far = |c: f32, s: f32| (b[0] - (a[0] * c - a[1] * s)).abs() + (b[1] - (a[0] * s + a[1] * c)).abs();
    if far((-t).cos(), (-t).sin()) <= far(t.cos(), t.sin()) {
        -t
    } else {
        t
    }
}

/// `sub_140277930`: the yaw and the pitch with which a gimbal whose
/// component has these axes in the world (the rows of `X * [C | p]`)
/// looks along `d`: the yaw turns the direction's (x, z) in that frame
/// onto (0, 1); the pitch, with that yaw taken out, turns (y, what is
/// left along -z) onto (1, 0).
fn gimbal_angles(axes: [V3; 3], d: [f64; 3]) -> (f32, f32) {
    let [rx, ry, rz] = axes.map(|a| a.map(f64::from));
    let along = |r: [f64; 3]| r[1] * d[1] + r[0] * d[0] + r[2] * d[2];
    let (x, z) = (along(rx) as f32, along(rz) as f32);
    let l = (z * z + x * x).sqrt();
    let yaw = angle_onto(if l <= 0.0 { [1.0, 0.0] } else { [x / l, z / l] }, [0.0, 1.0]);
    let (ms, mc) = (f64::from(-yaw.sin()), f64::from(-yaw.cos()));
    let y = along(ry) as f32;
    let w = ((ms * rx[1] + mc * rz[1]) * d[1] + (ms * rx[0] + mc * rz[0]) * d[0] + (ms * rx[2] + mc * rz[2]) * d[2]) as f32;
    let l = (w * w + y * y).sqrt();
    (yaw, angle_onto(if l <= 0.0 { [1.0, 0.0] } else { [y / l, w / l] }, [1.0, 0.0]))
}

impl Camera {
    /// Where the camera looks in the world with these angles and where
    /// its ray starts: the y of `F = X * [C | p] * M_def * Ry * [Rx | c]`
    /// and `F` applied to (0, 0, -0.1, 1).
    fn aim(&self, frame: &BodyFrame, yaw: f32, pitch: f32) -> (V3, [f64; 3]) {
        let (at, _) = place(&self.mount, frame);
        let s = self.mount.signs();
        let along = frame.turn(self.mount.turn(mirrored(camera_turn([0.0, 1.0, 0.0], yaw, pitch, s), s)));
        let back = add(camera_turn([0.0, 0.0, -0.1], yaw, pitch, s), camera_turn(self.child, yaw, 0.0, s));
        let back = frame.turn(self.mount.turn(mirrored(back, s)));
        (along, [0, 1, 2].map(|k| at[k] + f64::from(back[k])))
    }

    /// 5 (`sub_140275100`).
    fn tick(&mut self, bools: &mut [bool], numbers: &mut [f32], composites: &mut [Composite], place_in: Option<(&BodyFrame, &dyn Sensing)>, power: &mut Grid) -> bool {
        let b = |k: u32| bools[(self.bools + k) as usize];
        let n = |k: u32| numbers[(self.numbers + k) as usize];
        // 0x1402751B4: what it draws each tick is what it works by.
        let mut level = power.consume(self.electric, CAMERA_DRAW);
        let powered = level > CAMERA_LEAST_POWER;
        // comp+1729 / +1730: "Stabilised" and "Tracking" count only with
        // power. Whatever the camera is, what it would keep follows it
        // while it is not kept: where it looks, as the tick found it
        // (+1680, of length one), and its ray's last point (+1704).
        let (stabilised, tracking) = (powered && b(2), powered && b(3));
        let found = place_in.map(|(frame, _)| self.aim(frame, self.yaw, self.pitch));
        if let (false, Some((along, _))) = (stabilised, found) {
            self.look = unit(along.map(f64::from));
        }
        if !tracking {
            self.target = self.point;
        }
        if self.gimbal {
            let (yaw, pitch) = (self.yaw, self.pitch);
            if self.rated {
                // A rate that is no number moves nothing (both compares
                // fail, 0x1402757F3..0x14027582E); without power both rates
                // are 0.
                let dead = |v: f32| if !powered || !(v.abs() >= 0.1) { 0.0 } else { (v - 0.1 * v.signum()) / 0.9 };
                let (by_yaw, by_pitch) = ((dead(n(1)) * 0.01).clamp(-1.0, 1.0), (dead(n(2)) * 0.01).clamp(-1.0, 1.0));
                // The direction a stabilised or tracking gimbal is to look
                // along: to its point when it tracks (from where its ray
                // starts), else the one it keeps; (1, 0, 0) for none.
                let wanted = match (found, place_in) {
                    (Some((_, start)), Some((frame, _))) if tracking => {
                        Some((frame, unit_or_x([0, 1, 2].map(|k| self.target[k] - start[k]))))
                    }
                    (Some(_), Some((frame, _))) if stabilised => Some((frame, unit_or_x(self.look))),
                    _ => None,
                };
                // Not held within any limit (0x14027585A..0x1402758A4,
                // then stored at 0x140275CD1).
                self.yaw += by_yaw;
                self.pitch += by_pitch;
                if let Some((frame, direction)) = wanted {
                    // The angles that would look along it
                    // (`sub_140277930`, in the component's own frame
                    // `X * [C | p]`), and how far each is from the
                    // gimbal's, within half a turn either way.
                    let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|axis| frame.turn(self.mount.turn(axis)));
                    let (to_yaw, to_pitch) = gimbal_angles(axes, direction);
                    let half = |v: f32| {
                        let a = v - -std::f32::consts::PI;
                        (a - (a / TURN).floor() * TURN) - std::f32::consts::PI
                    };
                    let (off_yaw, off_pitch) = (half(to_yaw - self.yaw), half(to_pitch - self.pitch));
                    if by_yaw != 0.0 || by_pitch != 0.0 {
                        // A rate moves it: what it keeps is taken afresh,
                        // from the frame the tick found it in.
                        if let (true, Some((along, _))) = (stabilised, found) {
                            self.look = unit(along.map(f64::from));
                        }
                        if tracking {
                            self.target = self.point;
                        }
                    } else {
                        // Towards it, a hundredth of a radian a tick each
                        // (no number goes the positive way: `fminf`).
                        if off_yaw <= 0.0 {
                            if off_yaw < 0.0 {
                                self.yaw += (-0.01f32).max(off_yaw);
                            }
                        } else {
                            self.yaw += 0.01f32.min(off_yaw);
                        }
                        if off_pitch <= 0.0 {
                            if off_pitch < 0.0 {
                                self.pitch += (-0.01f32).max(off_pitch);
                            }
                        } else {
                            self.pitch += 0.01f32.min(off_pitch);
                        }
                    }
                }
            } else {
                // `maxss` / `minss`: no number reads as -1 (0x140275F54..);
                // without power both read 0 (0x140275F25..0x140275F4B).
                let (y, p) = if powered { (n(1), n(2)) } else { (0.0, 0.0) };
                self.yaw = y.max(-1.0).min(1.0) * TURN;
                self.pitch = p.max(-1.0).min(1.0) * CAMERA_PITCH_LIMIT;
            }
            // A gimbal that moved draws again, and works by that
            // (0x140275C7D..0x140275CC7).
            if (pitch - self.pitch).abs() > 0.001 || (yaw - self.yaw).abs() > 0.001 {
                level = power.consume(self.electric, CAMERA_TURN_DRAW);
            }
        }
        // 0x140275CFC..0x140276112: a ray of 500 m, 4000 for a laser
        // camera, from 0.1 behind its point along its look. With its laser
        // switched on the first thing met that is not its own body ends
        // it: the distance, and the point 0.1 short of what was met, a
        // laser spot for a laser camera. With the laser off whatever is met
        // gives the distance 0 and is kept as the point: the walk goes on
        // to the last thing along the ray.
        let range = if self.laser { 4000.0f32 } else { 500.0 };
        let mut hit = false;
        let distance = if level <= CAMERA_LEAST_POWER {
            0.0
        } else if let Some((frame, world)) = place_in {
            // `F = X * [C | p] * M_def * Ry * [Rx | c]`: the look is F's y,
            // the start F applied to (0, 0, -0.1, 1).
            let (along, start) = self.aim(frame, self.yaw, self.pitch);
            let end = [0, 1, 2].map(|k| start[k] + f64::from(along[k]) * f64::from(range));
            match world.meets_past(self.on, start, end, !b(1)) {
                Some(met) if b(1) => {
                    hit = true;
                    let far = apart(met, start);
                    self.point = [0, 1, 2].map(|k| met[k] - (met[k] - start[k]) / far * SHORT_OF);
                    if self.laser {
                        world.put_laser_spot(LaserSpot { at: self.point, wavelength: (n(3) + 0.5).floor() as i32, infrared: self.infrared });
                    }
                    far as f32
                }
                Some(met) => {
                    self.point = met;
                    0.0
                }
                None => range,
            }
        } else {
            range
        };
        let mut changed = false;
        // The composite out (0x14027611A..0x1402761A7): only bit 0 and
        // channels 1 to 5 are written.
        if self.rated {
            let out = &mut composites[self.out as usize];
            let before = *out;
            out.bools = (out.bools & !1) | u32::from(hit);
            out.numbers[0] = self.point[0] as f32;
            out.numbers[1] = self.point[1] as f32;
            out.numbers[2] = self.point[2] as f32;
            out.numbers[3] = self.pitch / TURN;
            out.numbers[4] = self.yaw / TURN;
            changed |= *out != before;
        }
        // An endless distance reads 0 (`_fdclass == 1`, 0x1402760F6).
        let distance = if distance.is_infinite() { 0.0 } else { distance };
        changed |= numbers[self.distance as usize] != distance;
        numbers[self.distance as usize] = distance;
        changed
    }
}

/// What an indicator (class 21) draws and, for a laser beacon (type 10),
/// the spot it lights (`sub_1402F8BA0`): every type but 8 draws 1e-4 a
/// tick while on (0x1402F8C95..0x1402F8CAD); a beacon that is on, got
/// some of that and is not damaged leaves a laser spot a quarter metre
/// along its mirrored +y (`C * (0, sy 0.25, 0)`, 0x1402F8D2C..0x1402F902C)
/// with the wavelength of its first number input rounded and its
/// `is_infrared`. Its sounds (types 6, 7, 8, 11, `a16+888`) are for the
/// microphones and are not made here.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lamp {
    pub part: u32,
    pub electric: u32,
    pub draws: bool,
    /// A beacon's mount and `is_infrared`.
    pub beacon: Option<(Mount, bool)>,
}

/// The draw of [`Lamp`].
pub const LAMP_DRAW: f32 = 0.000_099_999_997;
/// The laser beacon's `indicator_type`.
pub const INDICATOR_BEACON: u32 = 10;

impl Lamp {
    /// Whether an indicator of this type has anything for [`Lamp::tick`].
    pub fn of(indicator_type: u32) -> bool {
        indicator_type <= 11 && indicator_type != 8
    }

    /// One tick: `on` its `value_bool` this tick, `first` its first
    /// number input; `damaged`, a beacon draws and lights nothing
    /// (`sub_14034CA80`, line 163).
    pub fn tick(&self, on: bool, first: f32, place: Option<(&BodyFrame, &dyn Sensing)>, power: &mut Grid, damaged: bool) {
        if !(self.draws && on) {
            return;
        }
        let got = power.consume(self.electric, LAMP_DRAW);
        if let (Some((mount, infrared)), Some((frame, world)), true) = (self.beacon, place, got > 0.0 && !damaged) {
            let s = mount.signs();
            let at = frame.point(frame.turn(add(mount.position, mount.turn(mirrored([0.0, 0.25, 0.0], s)))));
            world.put_laser_spot(LaserSpot { at, wavelength: (first + 0.5).floor() as i32, infrared });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A radar's azimuth is an arc cosine with a sign (`sub_1400D8B70`):
    /// to the x side above 0, nothing at all within some 1e-4 of ahead,
    /// then only the angles whose cosine is 1 less a few times 2^-24, the
    /// first 5.5e-5 turns; straight up it is a quarter.
    #[test]
    fn a_radars_azimuth_goes_in_the_steps_of_an_arc_cosine() {
        let at = |u: V3| angles(u, [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]);
        for (x, z) in [(0.6f32, 0.8f32), (-0.6, 0.8), (0.8, -0.6), (-0.8, -0.6)] {
            let (azimuth, elevation) = at([x, 0.0, z]);
            assert!((azimuth - x.atan2(z) / TURN).abs() < 1e-5 && elevation.abs() < 1e-6, "{x} {z}: {azimuth} {elevation}");
        }
        assert_eq!(at([1e-4, 0.0, 1.0]).0, 0.0);
        let steps: Vec<f32> = (0..100).map(|k| at([k as f32 * 1e-5, 0.0, 1.0]).0).filter(|a| *a != 0.0).collect();
        assert!(steps.len() > 50);
        for a in steps {
            let k = (a * TURN).powi(2) * 8_388_608.0;
            assert!(k > 0.9 && (k - k.round()).abs() < 0.01, "{a}: {k}");
        }
        assert_eq!(at([0.0, 1.0, 0.0]), (0.25, 0.25));
    }

    /// `sub_140351230`: the host's launch is request 87 from the voxel in
    /// front of the launcher, along its y axis at the muzzle velocity plus
    /// the body's motion there, with the colour and flags of its settings;
    /// the tick it launches is the only one.
    #[test]
    fn a_flare_launcher_launches_once_from_its_front_voxel() {
        // A body at (10, 0, 0) turned a quarter about z (its y is -x in
        // the world), moving 2 m/s along z, spinning 1 rad/s about y.
        let h = std::f32::consts::FRAC_1_SQRT_2;
        let frame = BodyFrame::new([10.0, 0.0, 0.0], [0.0, 0.0, h, h], [0.0, 0.0, 2.0], [0.0, 1.0, 0.0], 1.0);
        let launch = FlareLaunch { flare_type: 3, flare_color: 3, muzzle_velocity: 80.0, mount: Mount::new([4, 0, 0], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0, [0.0; 3]) };
        let body = launch.request(&frame);
        let f64_at = |k: usize| f64::from_le_bytes(body[k..k + 8].try_into().unwrap());
        let f32_at = |k: usize| f32::from_le_bytes(body[k..k + 4].try_into().unwrap());
        // The point (1, 0.25, 0) of the body: (-0.25, 1, 0) turned.
        let at = [f64_at(0), f64_at(8), f64_at(16)];
        assert!((at[0] - 9.75).abs() < 1e-5 && (at[1] - 1.0).abs() < 1e-5 && at[2].abs() < 1e-5, "{at:?}");
        // Out along -x at 80, plus 2 along z, plus spin x r = (0,1,0) x (-0.25,1,0) = (0,0,0.25).
        let v = [f32_at(24), f32_at(28), f32_at(32)];
        assert!((v[0] + 80.0).abs() < 1e-3 && v[1].abs() < 1e-3 && (v[2] - 2.25).abs() < 1e-4, "{v:?}");
        assert_eq!(f32_at(36), 80.0);
        assert_eq!(i32::from_le_bytes(body[40..44].try_into().unwrap()), -8_328_961);
        assert_eq!(&body[44..50], &[1, 0, 1, 1, 1, 0]);
        let other = FlareLaunch { flare_type: 4, flare_color: 1, ..launch }.request(&frame);
        assert_eq!(i32::from_le_bytes(other[40..44].try_into().unwrap()), -14_663_425);
        assert_eq!(&other[44..50], &[1, 0, 0, 0, 0, 1]);

        let mut signal = Signal::Flare { input: 0, output: 1, launched: false, armed: false, launch };
        let mut bools = [true, false];
        assert!(signal.launches(&bools).is_some());
        let mut power = Grid::default();
        signal.tick(&mut bools, &mut [], &mut [], None, &mut power, false);
        assert!(signal.launches(&bools).is_none());
    }

    fn record(key: u32, flags: u8, frequency: i32, range: f32, at: [f64; 3], transmitting: bool, first: f32) -> RadioRecord {
        let mut data = Composite::default();
        data.numbers[0] = first;
        data.bools = 1;
        RadioRecord { key: (key, 0), flags, frequency, range, power: 1.0, position: at, dish: [0.0, 1.0, 0.0], transmitting, data }
    }

    const V2: u8 = 1 | REC_DATA;

    /// `sub_140275100`: a gimbal moved by rates turns past the manual
    /// gimbal's reach and ignores a rate that is no number; a manual one
    /// reads no number as -1.
    #[test]
    fn a_camera_gimbal_by_rates_has_no_limit() {
        let mount = Mount::new([0, 0, 0], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0, [0.0; 3]);
        let mut camera = Camera { bools: 0, numbers: 0, distance: 5, out: 0, mount, gimbal: true, laser: false, rated: true, infrared: false, yaw: 0.0, pitch: 0.0, electric: NONE, child: [0.0; 3], point: [0.0; 3], look: [0.0; 3], target: [0.0; 3], pivots: false, on: 0 };
        let (mut bools, mut numbers, mut composites) = ([false; 4], [0.0f32; 6], [Composite::default(); 1]);
        let mut power = Grid::default();
        power.infinite = true;
        numbers[2] = 1.0;
        for _ in 0..300 {
            camera.tick(&mut bools, &mut numbers, &mut composites, None, &mut power);
        }
        assert!((camera.pitch - 3.0).abs() < 1e-3, "{}", camera.pitch);
        numbers[1] = f32::NAN;
        camera.tick(&mut bools, &mut numbers, &mut composites, None, &mut power);
        assert_eq!(camera.yaw, 0.0);
        camera.rated = false;
        camera.tick(&mut bools, &mut numbers, &mut composites, None, &mut power);
        assert_eq!((camera.yaw, camera.pitch), (-TURN, CAMERA_PITCH_LIMIT));
        // Without power a manual gimbal reads 0 and a gimbal by rates
        // stands (0x140275F25, 0x1402757F6).
        let mut none = Grid::default();
        camera.tick(&mut bools, &mut numbers, &mut composites, None, &mut none);
        assert_eq!((camera.yaw, camera.pitch), (0.0, 0.0));
        camera.rated = true;
        numbers[1] = 1.0;
        camera.tick(&mut bools, &mut numbers, &mut composites, None, &mut none);
        assert_eq!((camera.yaw, camera.pitch), (0.0, 0.0));
        // Unpowered, it reads no distance; powered and out of the world,
        // its whole range.
        assert_eq!(numbers[5], 0.0);
        camera.tick(&mut bools, &mut numbers, &mut composites, None, &mut power);
        assert_eq!(numbers[5], 500.0);
    }

    /// `sub_140275100`'s stabiliser and tracker, for a gimbal by rates: a
    /// stabilised one keeps looking the way it looked when the switch came
    /// on, however its body is turned after, a hundredth of a radian a tick
    /// in yaw and in pitch; a tracking one looks at the point its ray last
    /// met; a rate moves either and what it keeps is taken afresh; without
    /// power neither holds.
    #[test]
    fn a_stabilised_gimbal_keeps_its_direction_and_a_tracking_one_its_point() {
        struct Nothing;
        impl Sensing for Nothing {}
        let world = Nothing;
        let mount = Mount::new([0, 0, 0], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0, [0.0; 3]);
        let mut camera = Camera { bools: 0, numbers: 0, distance: 5, out: 0, mount, gimbal: true, laser: false, rated: true, infrared: false, yaw: 0.0, pitch: 0.0, electric: NONE, child: [0.0; 3], point: [0.0; 3], look: [0.0; 3], target: [0.0; 3], pivots: false, on: 0 };
        let (mut bools, mut numbers, mut composites) = ([false; 4], [0.0f32; 6], [Composite::default(); 1]);
        let mut power = Grid::default();
        power.infinite = true;
        let level = BodyFrame::new([0.0, 10.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0);
        // Not stabilised: what it would keep follows it - its +y.
        camera.tick(&mut bools, &mut numbers, &mut composites, Some((&level, &world)), &mut power);
        assert!((camera.look[1] - 1.0).abs() < 1e-6 && camera.look[0].abs() < 1e-6, "{:?}", camera.look);
        // Stabilised, and the body rolled 0.3 rad about z and yawed 0.2
        // about y: it comes back to the world's +y, no faster than a
        // hundredth of a radian a tick each way. Looking near its own +y
        // the yaw that does it is a quarter turn (`sub_140277930` turns
        // the direction's x, z onto z): 157 ticks of it.
        bools[2] = true;
        let quarter = |axis: usize, angle: f32| {
            let mut q = [0.0f32, 0.0, 0.0, (angle * 0.5).cos()];
            q[axis] = (angle * 0.5).sin();
            q
        };
        let (a, b) = (quarter(2, 0.3), quarter(1, 0.2));
        // a then b.
        let both = [
            b[3] * a[0] + b[0] * a[3] + b[1] * a[2] - b[2] * a[1],
            b[3] * a[1] - b[0] * a[2] + b[1] * a[3] + b[2] * a[0],
            b[3] * a[2] + b[0] * a[1] - b[1] * a[0] + b[2] * a[3],
            b[3] * a[3] - b[0] * a[0] - b[1] * a[1] - b[2] * a[2],
        ];
        let turned = BodyFrame::new([0.0, 10.0, 0.0], both, [0.0; 3], [0.0; 3], 1.0);
        let up = |camera: &Camera, frame: &BodyFrame| camera.aim(frame, camera.yaw, camera.pitch).0[1];
        assert!(up(&camera, &turned) < 0.97);
        let mut last = (camera.yaw, camera.pitch);
        for _ in 0..200 {
            camera.tick(&mut bools, &mut numbers, &mut composites, Some((&turned, &world)), &mut power);
            assert!((camera.yaw - last.0).abs() <= 0.010_001 && (camera.pitch - last.1).abs() <= 0.010_001);
            last = (camera.yaw, camera.pitch);
        }
        assert!(up(&camera, &turned) > 0.999_99, "{} {} {}", up(&camera, &turned), camera.yaw, camera.pitch);
        assert!((camera.look[1] - 1.0).abs() < 1e-6, "what it keeps is not changed by keeping it: {:?}", camera.look);
        // A rate moves it (in pitch: turning about its look, near the
        // world's up, would change little) and what it keeps is where it
        // then looks.
        numbers[2] = 1.0;
        for _ in 0..30 {
            camera.tick(&mut bools, &mut numbers, &mut composites, Some((&turned, &world)), &mut power);
        }
        numbers[2] = 0.0;
        let (yaw, pitch) = (camera.yaw, camera.pitch);
        for _ in 0..30 {
            camera.tick(&mut bools, &mut numbers, &mut composites, Some((&turned, &world)), &mut power);
        }
        assert!((camera.yaw - yaw).abs() < 0.011 && (camera.pitch - pitch).abs() < 0.011, "it stays where the rate left it: {} {yaw}", camera.yaw);
        assert!(camera.look[1] < 0.99, "{:?}", camera.look);
        // Tracking: it turns to the point its ray last met and stays on it.
        bools[2] = false;
        camera.point = [30.0, 25.0, -40.0];
        camera.tick(&mut bools, &mut numbers, &mut composites, Some((&turned, &world)), &mut power);
        bools[3] = true;
        for _ in 0..700 {
            camera.tick(&mut bools, &mut numbers, &mut composites, Some((&turned, &world)), &mut power);
        }
        assert_eq!(camera.target, [30.0, 25.0, -40.0]);
        let (along, start) = camera.aim(&turned, camera.yaw, camera.pitch);
        let to = [0, 1, 2].map(|k| camera.target[k] - start[k]);
        let l = (to[0] * to[0] + to[1] * to[1] + to[2] * to[2]).sqrt();
        let cosine = (0..3).map(|k| f64::from(along[k]) * to[k] / l).sum::<f64>();
        assert!(cosine > 0.999_99, "{cosine}");
        // Without power it neither tracks nor moves.
        let (yaw, pitch) = (camera.yaw, camera.pitch);
        let other = BodyFrame::new([0.0, 10.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0);
        let mut none = Grid::default();
        for _ in 0..20 {
            camera.tick(&mut bools, &mut numbers, &mut composites, Some((&other, &world)), &mut none);
        }
        assert_eq!((camera.yaw, camera.pitch), (yaw, pitch));
    }

    /// A mirrored radio's dish and a mirrored radar's axes turn with the
    /// mirror (`sub_1400CDAE0(comp+0x30, diag(s))`).
    #[test]
    fn mirrored_dishes_and_radars_turn_with_their_mirror() {
        let frame = BodyFrame::new([0.0; 3], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0);
        let plain = Mount::new([0, 0, 0], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0, [0.0; 3]);
        let flipped = Mount::new([0, 0, 0], [1, 0, 0, 0, 1, 0, 0, 0, 1], 2 | 1, [0.0; 3]);
        let (_, axes) = place(&plain, &frame);
        let (_, flipped_axes) = place(&flipped, &frame);
        assert_eq!(flipped_axes[0], scale(axes[0], -1.0));
        assert_eq!(flipped_axes[1], scale(axes[1], -1.0));
        assert_eq!(flipped_axes[2], axes[2]);
        let d = dish_axis(0.05, 0.1);
        assert_eq!(mirrored(d, flipped.signs()), [-d[0], -d[1], d[2]]);
    }

    /// A laser beacon that is on and powered lights a spot a quarter metre
    /// along its mirrored +y with its first input's wavelength
    /// (`sub_1402F8BA0`, 0x1402F8D12..0x1402F902C); without power, none.
    #[test]
    fn a_laser_beacon_lights_a_spot_while_powered() {
        struct Spots(std::cell::RefCell<Vec<LaserSpot>>);
        impl Sensing for Spots {
            fn put_laser_spot(&self, spot: LaserSpot) {
                self.0.borrow_mut().push(spot);
            }
        }
        let world = Spots(Default::default());
        let frame = BodyFrame::new([0.0, 10.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0);
        let mount = Mount::new([4, 0, 0], [1, 0, 0, 0, 1, 0, 0, 0, 1], 2, [0.0; 3]);
        let lamp = Lamp { part: 0, electric: NONE, draws: true, beacon: Some((mount, true)) };
        lamp.tick(true, 2.6, Some((&frame, &world)), &mut Grid::default(), false);
        assert!(world.0.borrow().is_empty());
        let mut power = Grid::default();
        power.infinite = true;
        lamp.tick(false, 2.6, Some((&frame, &world)), &mut power, false);
        assert!(world.0.borrow().is_empty());
        lamp.tick(true, 2.6, Some((&frame, &world)), &mut power, false);
        let spot = world.0.borrow()[0];
        assert_eq!((spot.at, spot.wavelength, spot.infrared), ([1.0, 9.75, 0.0], 3, true));
        assert!(Lamp::of(10) && Lamp::of(0) && !Lamp::of(8) && !Lamp::of(12));
    }

    /// A monitor's size is its definition's `<voxel_min>`..`<voxel_max>`;
    /// a mirrored copy's are its voxels' bounds (`sub_140238870`).
    #[test]
    fn a_monitor_is_sized_by_its_voxel_bounds() {
        let voxel = |x: i32, z: i32| crate::definition::Voxel { position: [x, 0, z], flags: 1, shape: 0 };
        let mut d = ComponentDefinition { class: CLASS_MONITOR, voxels: vec![voxel(0, 0), voxel(2, 1)], ..Default::default() };
        d.signal.voxel_max = [1, 0, 0];
        assert_eq!(monitor_bounds(&d, false), ([0; 3], [1, 0, 0]));
        assert_eq!(monitor_bounds(&d, true), ([0; 3], [2, 0, 1]));
        d.voxels.iter_mut().for_each(|v| v.flags = 0);
        assert_eq!(monitor_bounds(&d, true), ([0; 3], [0; 3]));
    }

    /// The power of two radios scales the range they hear each other in.
    #[test]
    fn a_radio_hears_by_its_power() {
        let i = record(1, V2, 1, 100.0, [0.0, 0.0, 0.0], false, 0.0);
        let mut j = record(2, V2, 1, 100.0, [100.0, 0.0, 0.0], true, 0.0);
        j.power = 0.5;
        // r = 200 * 0.5 = 100: at 100 m the strength is 0.
        assert!(strength(&i, &j).abs() < 1e-5);
        j.power = 0.0;
        assert_eq!(strength(&i, &j), 0.0);
    }

    /// `Ry(yaw) * Rx(pitch) * (0, 1, 0)` (`sub_140275100`), and with the
    /// definition mirrored in x the yaw turns the other way.
    #[test]
    fn a_camera_is_pitched_about_x_and_then_yawed_about_y() {
        let (y, p) = (0.7f32, 0.4f32);
        let got = camera_turn([0.0, 1.0, 0.0], y, p, [1.0; 3]);
        let want = [p.sin() * y.sin(), p.cos(), p.sin() * y.cos()];
        for i in 0..3 {
            assert!((got[i] - want[i]).abs() < 1e-6, "{got:?} {want:?}");
        }
        let mirrored = camera_turn([0.0, 1.0, 0.0], y, p, [-1.0, 1.0, 1.0]);
        assert!((mirrored[0] + want[0]).abs() < 1e-6 && (mirrored[2] - want[2]).abs() < 1e-6, "{mirrored:?}");
    }

    /// `W * Ry(yaw) * Rz(pitch) * (0, 1, 0)` (`sub_140346850`): the
    /// pitch tips +y toward -x, the yaw then swings that about +y.
    #[test]
    fn a_dish_is_pitched_about_z_and_then_yawed_about_y() {
        let (p, y) = (0.1f32 * TURN, 0.25f32 * TURN);
        let want = [-p.sin() * y.cos(), p.cos(), p.sin() * y.sin()];
        let got = dish_axis(0.1, 0.25);
        for i in 0..3 {
            assert!((got[i] - want[i]).abs() < 1e-5, "{got:?} {want:?}");
        }
        assert_eq!(dish_axis(0.0, 0.3).map(|v| (v * 1e5).round() / 1e5), [0.0, 1.0, 0.0]);
    }

    /// What [`match_radios`] did before it searched: every pair looked at.
    fn every_pair(records: &[RadioRecord]) -> Vec<(RadioKey, Heard)> {
        let mut run = records.to_vec();
        run.sort_by_key(|r| (r.frequency, r.key));
        let mut heard = Vec::new();
        for i in run.iter().filter(|r| receives(r)) {
            let mut best: Option<(&RadioRecord, f32)> = None;
            for j in run.iter().filter(|j| j.frequency == i.frequency && j.key != i.key && sends(j)) {
                let x = i.flags ^ j.flags;
                let s = strength(i, j);
                if (x & REC_VIDEO == 0 || x & REC_DATA == 0) && s > best.map_or(0.0, |(_, s)| s) {
                    best = Some((j, s));
                }
            }
            if let Some((j, s)) = best {
                heard.push((i.key, Heard { from: j.key, data: (i.flags & j.flags & REC_DATA != 0).then_some(j.data), strength: s }));
            }
        }
        heard.sort_by_key(|(key, _)| *key);
        heard
    }

    /// Radios thrown about as builds and hostile documents have them: the
    /// search finds what looking at every pair finds, and of thousands in
    /// one place looks at a few each.
    #[test]
    fn many_radios_hear_whom_they_heard_when_every_pair_was_looked_at() {
        let mut state = 0x9e37_79b9u64;
        let mut next = move |n: u64| {
            state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
            (state >> 33) % n
        };
        let mut thrown = |count: u32, wide: u64, odd: bool| -> Vec<RadioRecord> {
            (0..count)
                .map(|key| {
                    let kinds = [V2, 1 | REC_VIDEO, 1 | REC_RECEIVES | REC_SENDS, 1 | REC_SENDS | REC_DATA | REC_VIDEO, V2 | REC_DISH];
                    let flags = kinds[next(if odd { 5 } else { 1 }) as usize];
                    let at = [0; 3].map(|_| next(wide) as f64 * 0.25 - 20.0);
                    let range = [50.0, 300.0, 5000.0][next(3) as usize];
                    let mut r = record(key, flags, next(if odd { 2 } else { 1 }) as i32, range, at, next(2) == 0, key as f32);
                    if odd {
                        r.power = [1.0, 0.37, 1e-3, 0.0, f32::NAN][next(5) as usize];
                        r.dish = [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0]][next(2) as usize];
                        match next(60) {
                            0 => r.position[1] = f64::NAN,
                            1 => r.position[0] = f64::INFINITY,
                            2 => r.position[1] = -1e30,
                            3 => r.position[2] = 1e12,
                            _ => {}
                        }
                    }
                    r
                })
                .collect()
        };
        let mut room = Matching::default();
        for round in 0..60 {
            for wide in [1, 30, 4000, 4_000_000] {
                let mut records = thrown(20 + round * 7, wide, round % 4 != 0);
                if round % 10 == 9 {
                    records[3].power = -0.5;
                    records[8].power = -1.0;
                }
                let every = every_pair(&records);
                let mut heard = Vec::new();
                match_radios(&mut records, &mut heard, &mut room);
                assert_eq!(format!("{heard:?}"), format!("{every:?}"), "round {round}, {wide}");
            }
        }
        // Ten thousand on one frequency, half of them receivers: of 50
        // million pairs hardly any.
        for wide in [60, 1] {
            let mut records = thrown(10_000, wide, false);
            match_radios(&mut records, &mut Vec::new(), &mut room);
            assert!(room.pairs < 2_500_000, "{} pairs", room.pairs);
        }
    }

    #[test]
    fn a_receiver_hears_the_strongest_sender_of_its_frequency_within_the_sum_of_the_ranges() {
        let mut records = vec![
            record(1, V2, 7, 100.0, [0.0, 10.0, 0.0], true, 1.5),
            record(2, V2, 7, 100.0, [100.0, 10.0, 0.0], false, 0.0),
            record(3, V2, 8, 100.0, [50.0, 10.0, 0.0], false, 0.0),
            record(4, V2, 7, 100.0, [250.0, 10.0, 0.0], false, 0.0),
            // A second sender on 7, further from 2.
            record(5, V2, 7, 1000.0, [-500.0, 10.0, 0.0], true, 2.5),
        ];
        let mut heard = Vec::new();
        match_radios(&mut records, &mut heard, &mut Matching::default());
        // 2 hears 1 at 100 m of 200: 0.5; 5 at 600 of 1100: 0.4545.
        let h = find(&heard, (2, 0)).expect("2 hears");
        assert!((h.strength - 0.5).abs() < 1e-4 && h.data.unwrap().numbers[0] == 1.5, "{h:?}");
        // 3 is on another frequency; 4 is 250 m from 1 (out of 200) but
        // 750 m from 5 (of 1100).
        assert_eq!(find(&heard, (3, 0)), None);
        let h = find(&heard, (4, 0)).expect("4 hears 5");
        assert!((h.strength - (1.0 - 750.0 / 1100.0)).abs() < 1e-4 && h.data.unwrap().numbers[0] == 2.5);
        // A sender hears nothing.
        assert_eq!(find(&heard, (1, 0)), None);
        // A video radio does not carry data to a v2 one.
        let mut records = vec![record(1, 1 | REC_SENDS | REC_VIDEO, 3, 10000.0, [0.0; 3], false, 1.0), record(2, V2, 3, 100.0, [5.0, 0.0, 0.0], false, 0.0)];
        match_radios(&mut records, &mut heard, &mut Matching::default());
        assert!(heard.is_empty());
        // An old radio (receives and sends) hears another but gets no data.
        let old = 1 | REC_RECEIVES | REC_SENDS;
        let mut records = vec![record(1, old, 3, 100.0, [0.0; 3], false, 1.0), record(2, old, 3, 100.0, [50.0, 0.0, 0.0], false, 0.0)];
        match_radios(&mut records, &mut heard, &mut Matching::default());
        assert_eq!(heard.len(), 2);
        assert!(heard.iter().all(|(_, h)| h.data.is_none() && (h.strength - 0.75).abs() < 1e-4));
    }

    #[test]
    fn altitude_widens_and_water_narrows_the_range() {
        let i = record(1, V2, 1, 100.0, [0.0, 0.0, 0.0], false, 0.0);
        let j = record(2, V2, 1, 100.0, [100.0, 0.0, 0.0], true, 0.0);
        assert!((strength(&i, &j) - 0.5).abs() < 1e-5);
        // Both high up: 128000 more each.
        let high = |mut r: RadioRecord| {
            r.position[1] = 40000.0;
            r
        };
        let s = strength(&high(i), &high(j));
        assert!(s > 0.999, "{s}");
        // One 10 m under water, the other at 0: a quarter of the range.
        let mut deep = j;
        deep.position = [20.0, -10.0, 0.0];
        let d = (20.0f32 * 20.0 + 10.0 * 10.0).sqrt();
        assert!((strength(&i, &deep) - (1.0 - d / 50.0)).abs() < 1e-4);
    }
}
