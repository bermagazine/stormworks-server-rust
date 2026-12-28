//! Our physics held against the original's: the same vehicle file, put
//! where the original was made to put it, given the same inputs at the same
//! ticks, and how far apart the two end up.
//!
//! What the original did comes from trajectory files
//! (`tools/extract_trajectory.py`, made from a recording of
//! `tools/capture_original.py`; `reference/notes/ground_truth.md`): the spawn
//! matrix, the tiles near it, the inputs by tick, and every
//! `set_vehicle_body_motion_state` (event 129) of the vehicle. The pose
//! compared is that of the event's reference body - its first element of
//! kind 1, or its first element when it has none - which is the centre of
//! mass of the vehicle's heaviest body in world coordinates; ours is taken
//! from the event this server would send ([`Vehicle::motion`]) every tick.
//!
//! The test prints and checks only that the scenario runs: the differences
//! are the to-do list of the physics work, not yet a bar to pass.
//!
//! ```text
//! SW_TRUTH=<folder of *.traj> SW_GAME_ROM=<rom> cargo test -p sw-server groundtruth -- --nocapture
//! ```

use std::path::Path;
use std::sync::Arc;

use sw_core::drive::seat::{feed, InputBlock};
use sw_core::weather::{Clock, Noise, Weather};
use sw_proto::world::BodyMotion;
use sw_proto::{Event, Transform};

use crate::physics::Physics;
use crate::vehicle::{quaternion, rotate, Definition, Vehicle};

mod perf;

/// Ticks a second, of our physics (and, as far as is known, the original's).
const TICKS: f64 = 60.0;
/// Our ticks simulated before the original's trajectory is matched to ours:
/// no scenario gives an input this early.
const MATCH_TICKS: u32 = 150;

/// The object id of the scripted client's character, which sits where the
/// recording's client sat.
const TRUTH_CHARACTER: u32 = 1;

#[derive(Debug, Clone, Copy, PartialEq)]
struct Pose {
    at: [f64; 3],
    rot: [f32; 4],
}

impl Pose {
    /// The pose a share of the way to another one, turning the short way.
    fn toward(&self, to: &Pose, share: f64) -> Pose {
        let dot: f32 = (0..4).map(|i| self.rot[i] * to.rot[i]).sum();
        let sign = if dot < 0.0 { -1.0 } else { 1.0 };
        let mut rot = [0, 1, 2, 3].map(|i| self.rot[i] + (sign * to.rot[i] - self.rot[i]) * share as f32);
        let length = rot.iter().map(|c| c * c).sum::<f32>().sqrt();
        rot = if length > 0.0 { rot.map(|c| c / length) } else { self.rot };
        if share <= 0.0 {
            rot = self.rot;
        }
        Pose { at: [0, 1, 2].map(|i| self.at[i] + (to.at[i] - self.at[i]) * share), rot }
    }
}

#[derive(Debug, Clone, PartialEq)]
enum Input {
    Seat { body: u32, voxel: [i32; 3] },
    Unseat,
    Press { voxel: [i32; 3], pressed: bool },
    Buttons { words: [u64; 2], keys: String },
    /// What a script told a seat with `server.setVehicleSeat`: its first
    /// four axes and the hotkeys held. Nobody sits in it. The seat is that
    /// of any of the vehicles the document is cut into.
    Axes { voxel: [i32; 3], axes: [f32; 4], keys: u64 },
    /// The character moved this far from the vehicle (0: back beside it).
    Away(f64),
    /// Rain, fog, wind set (all 0: back to calm).
    Weather([f64; 3]),
}

/// One element of an event 129: its kind and, for kinds 1 and 2, its pose.
type Element = (u8, Option<Pose>);

/// What the original said besides motion: (tick, what).
#[derive(Debug, Clone, PartialEq)]
enum Said {
    /// Event 46: a change of the vehicle's state, so many bytes.
    State(u32),
    /// Event 53 (`damage`) or 52 (`contact`) on the vehicle or the other one.
    Damage { contact: bool, other: bool, body: u32, amount: f64, radius: f64 },
    /// Event 138: wind x, wind z, amplitude of the waves.
    Waves([f64; 3]),
}

/// The complete vehicle state the original had after applying an event 45
/// or 46 delta, as saved by `extract_trajectory.py`.
#[derive(Debug, Clone)]
struct RecordedState {
    tick: u32,
    event: u32,
    vehicle_id: Option<u32>,
    block: Vec<u8>,
}

/// An identified state record maps only to the first spawned cut group.
/// That is the group of body 0 in both the original spawn and Definition::cut.
fn state_id_matches_group(recorded: Option<u32>, group: usize, first_vehicle_id: u32) -> bool {
    // The original numbers the vehicles a document is cut into one after the
    // other, in the order of their groups, as ours are: the recorded id less
    // the first one is the group.
    recorded.map_or(true, |id| id.checked_sub(first_vehicle_id).is_some_and(|k| k as usize == group))
}

/// One trajectory file.
#[derive(Debug, Default)]
struct Truth {
    name: String,
    kind: String,
    file: String,
    spawn: Vec<f64>,
    vehicle: u32,
    end_tick: u32,
    tiles: Vec<(i32, i32, String)>,
    inputs: Vec<(u32, Input)>,
    /// (tick, reference pose)
    motion: Vec<(u32, Pose)>,
    /// (tick, every element), for the poses of the bodies against each other.
    elements: Vec<(u32, Vec<Element>)>,
    /// (tick, due tick) of each event 129.
    dues: Vec<(u32, u32)>,
    spawn_tick: u32,
    /// Original add_vehicle tick, after the asynchronous spawn load completed.
    load_tick: Option<u32>,
    /// Network tick and full weather clock at the scene snapshot.
    clock: Option<(u32, Clock)>,
    /// A vehicle spawned before this one (`other=`): file, spawn tick, matrix.
    other: Option<(String, u32, Vec<f64>)>,
    other_load_tick: Option<u32>,
    other_motion: usize,
    said: Vec<(u32, Said)>,
    states: Vec<RecordedState>,
    /// States of which only the change was recorded (`state_change`, words
    /// as `state_vehicle`, the bytes the event's own): what a client that
    /// never asked for the whole one is told ([`from_changes`]).
    changes: Vec<RecordedState>,
    /// What the original was run with: infinite batteries (`setting`).
    infinite_batteries: bool,
    /// The original handshake setting, when captured.
    infinite_fuel: Option<bool>,
    /// The handshake's `ceasefire` and `infinite_ammo` (`setting`); a
    /// recording that does not say ran with both on: every capture's
    /// message 7 has them so (2026-11-16..21, a player's included).
    ceasefire: Option<bool>,
    infinite_ammo: Option<bool>,
}

impl Truth {
    /// How many ticks after its `n`th pose the original meant to send the
    /// next one.
    fn due_after(&self, n: usize) -> i64 {
        let tick = self.motion[n].0;
        self.dues.iter().find(|(t, _)| *t == tick).map_or(5, |(t, due)| i64::from(*due) - i64::from(*t))
    }
}

fn parse(text: &str) -> Result<Truth, String> {
    let mut t = Truth::default();
    for (n, line) in text.lines().enumerate() {
        let words: Vec<&str> = line.split(' ').collect();
        let bad = || format!("line {}: {line:.80}", n + 1);
        let num = |i: usize| -> Result<f64, String> { words.get(i).and_then(|w| w.parse().ok()).ok_or_else(bad) };
        let int = |i: usize| -> Result<i64, String> { words.get(i).and_then(|w| w.parse().ok()).ok_or_else(bad) };
        match words[0] {
            "sw-groundtruth" if words.get(1) == Some(&"1") => {}
            "scenario" => t.name = words[1..].join(" "),
            "kind" => t.kind = words[1..].join(" "),
            "file" => t.file = words[1..].join(" "),
            "spawn" => t.spawn = (1..17).map(num).collect::<Result<_, _>>()?,
            "spawn_tick" => t.spawn_tick = int(1)? as u32,
            "load_tick" => t.load_tick = Some(u32::try_from(int(1)?).map_err(|_| bad())?),
            "clock" => {
                let value = |i| u32::try_from(int(i)?).map_err(|_| bad());
                // The file's ELAPSED is inferred as the day tick less the
                // scene's (`tools/extract_trajectory.py`); the original's
                // own counter (`CL+4`, what `sub_1401D71C0` drifts the
                // weather by and the parts' `& 0xF` looks go by) is one
                // more. Three loads sampled by `sub_1403C8E40` are bit
                // exact with one more and two are not without it
                // (`weather::tests::the_load_temperature_goes_by_the_elapsed_counter`).
                let elapsed = value(2)?.checked_add(1).ok_or_else(bad)?;
                t.clock = Some((value(1)?, Clock { elapsed, day_tick: value(3)?, day_ticks: value(4)?, month: value(5)?, seed: value(6)? }));
            }
            "other" => t.other = Some((words.get(1).ok_or_else(bad)?.to_string(), int(2)? as u32, (3..19).map(num).collect::<Result<_, _>>()?)),
            "other_load_tick" => t.other_load_tick = Some(u32::try_from(int(1)?).map_err(|_| bad())?),
            "other_motion" => t.other_motion += 1,
            "setting" => {
                if words.get(1) == Some(&"infinite_batteries") {
                    t.infinite_batteries = int(2)? != 0;
                }
                if words.get(1) == Some(&"infinite_fuel") {
                    t.infinite_fuel = Some(int(2)? != 0);
                }
                if words.get(1) == Some(&"ceasefire") {
                    t.ceasefire = Some(int(2)? != 0);
                }
                if words.get(1) == Some(&"infinite_ammo") {
                    t.infinite_ammo = Some(int(2)? != 0);
                }
            }
            // The extractor has already applied the event's delta to the
            // message-12 state block, so the last word is the complete block.
            "state" | "state_vehicle" | "state_change" => {
                let tick = int(1)? as u32;
                let (vehicle_id, delta_bytes, event, hex) = if words[0] != "state" {
                    (Some(int(2)? as u32), int(3)?, int(4)? as u32, *words.get(5).ok_or_else(bad)?)
                } else {
                    (None, int(2)?, int(3)? as u32, *words.get(4).ok_or_else(bad)?)
                };
                if hex.len() % 2 != 0 {
                    return Err(bad());
                }
                let mut block = Vec::with_capacity(hex.len() / 2);
                for i in (0..hex.len()).step_by(2) {
                    block.push(u8::from_str_radix(&hex[i..i + 2], 16).map_err(|_| bad())?);
                }
                let states = if words[0] == "state_change" { &mut t.changes } else { &mut t.states };
                states.push(RecordedState { tick, event, vehicle_id, block });
                if event != 45 {
                    t.said.push((tick, Said::State(delta_bytes as u32)));
                }
            }
            "damage" | "contact" => t.said.push((
                int(1)? as u32,
                Said::Damage { contact: words[0] == "contact", other: words.get(2) == Some(&"other"), body: int(3)? as u32, amount: num(4)?, radius: num(5)? },
            )),
            "wave" => t.said.push((int(1)? as u32, Said::Waves([num(2)?, num(3)?, num(4)?]))),
            "end_tick" => t.end_tick = int(1)? as u32,
            "vehicle" => t.vehicle = int(1)? as u32,
            "tile" => t.tiles.push((int(1)? as i32, int(2)? as i32, words.get(3).ok_or_else(bad)?.to_string())),
            "input" => {
                let tick = int(1)? as u32;
                let voxel = |at: usize| -> Result<[i32; 3], String> { Ok([int(at)? as i32, int(at + 1)? as i32, int(at + 2)? as i32]) };
                let input = match *words.get(2).ok_or_else(bad)? {
                    "seat" => Input::Seat { body: int(3)? as u32, voxel: voxel(4)? },
                    "unseat" => Input::Unseat,
                    "press" => Input::Press { voxel: voxel(4)?, pressed: int(7)? != 0 },
                    "buttons" => Input::Buttons {
                        words: [words[3].parse().map_err(|_| bad())?, words[4].parse().map_err(|_| bad())?],
                        keys: words.get(5).unwrap_or(&"-").to_string(),
                    },
                    "axes" => Input::Axes {
                        voxel: voxel(3)?,
                        axes: [num(6)? as f32, num(7)? as f32, num(8)? as f32, num(9)? as f32],
                        keys: int(10)? as u64,
                    },
                    "away" => Input::Away(num(3)?),
                    "weather" => Input::Weather([num(3)?, num(4)?, num(5)?]),
                    _ => return Err(bad()),
                };
                t.inputs.push((tick, input));
            }
            "motion" => {
                let tick = int(1)? as u32;
                t.dues.push((tick, int(2)? as u32));
                let count = int(3)? as usize;
                let mut at = 4;
                let mut elements = Vec::with_capacity(count);
                for _ in 0..count {
                    let kind = int(at)? as u8;
                    at += 1;
                    if kind == 0 {
                        elements.push((0, None));
                        continue;
                    }
                    let q = [num(at)? as f32, num(at + 1)? as f32, num(at + 2)? as f32, num(at + 3)? as f32];
                    elements.push((kind, Some(Pose { at: [num(at + 4)?, num(at + 5)?, num(at + 6)?], rot: q })));
                    at += 7;
                }
                let reference = elements.iter().find(|(k, _)| *k == 1).or(elements.first().filter(|(k, _)| *k == 2));
                if let Some((_, Some(pose))) = reference {
                    t.motion.push((tick, *pose));
                }
                t.elements.push((tick, elements));
            }
            _ => return Err(bad()),
        }
    }
    if t.spawn.len() != 16 || t.file.is_empty() || t.motion.is_empty() {
        return Err(format!("{}: no spawn, file or motion", t.name));
    }
    // Diagnostics: `SW_INFINITE_BATTERIES=0|1` runs every recording with
    // that setting whatever its `setting` line says.
    if let Ok(v) = std::env::var("SW_INFINITE_BATTERIES") {
        t.infinite_batteries = v != "0";
    }
    Ok(t)
}

/// The reference body of one of our events, as [`parse`] takes the
/// original's.
fn reference(event: &Event) -> Option<Pose> {
    let Event::SetVehicleBodyMotionState { bodies, .. } = event else { return None };
    let absolute = bodies.iter().find_map(|b| match b {
        BodyMotion::Absolute { rotation, position } => Some(Pose { at: *position, rot: *rotation }),
        _ => None,
    });
    absolute.or_else(|| match bodies.first() {
        Some(BodyMotion::Relative { rotation, position }) => Some(Pose { at: position.map(f64::from), rot: *rotation }),
        _ => None,
    })
}

fn heading(rot: [f32; 4]) -> f64 {
    let nose = rotate(rot, [0.0, 0.0, 1.0]);
    nose[0].atan2(nose[2]).to_degrees()
}

/// (pitch, roll) in degrees: how far the nose and the right side are up.
fn attitude(rot: [f32; 4]) -> (f64, f64) {
    let (nose, right) = (rotate(rot, [0.0, 0.0, 1.0]), rotate(rot, [1.0, 0.0, 0.0]));
    (nose[1].clamp(-1.0, 1.0).asin().to_degrees(), right[1].clamp(-1.0, 1.0).asin().to_degrees())
}

fn angle(a: [f32; 4], b: [f32; 4]) -> f64 {
    let dot: f64 = (0..4).map(|i| f64::from(a[i]) * f64::from(b[i])).sum();
    2.0 * dot.abs().min(1.0).acos().to_degrees()
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt()
}

/// A trajectory sampled at every one of our ticks.
struct Track(Vec<Pose>);

impl Track {
    fn at(&self, tick: i64) -> Pose {
        self.0[tick.clamp(0, self.0.len() as i64 - 1) as usize]
    }

    /// The original's: (tick, how many ticks later the next event is due,
    /// pose). It sends none while a body keeps still, so a pose holds until
    /// one due time before the next event, and goes straight to that one
    /// from there. The due time grows with the distance from the player
    /// (`5 + (distance - 100) / 10` ticks, `sub_1405C5F20`): held to the
    /// next event instead, a craft 1100 m away stands for 105 ticks and
    /// jumps them all at once, which reads as nearly twice its speed over
    /// one second.
    fn told(events: &[(i64, i64, Pose)], ticks: usize) -> Track {
        let mut out = Vec::with_capacity(ticks);
        let mut next = 0;
        for tick in 0..ticks as i64 {
            while next < events.len() && events[next].0 <= tick {
                next += 1;
            }
            let (Some(&(_, due, from)), to) = (events.get(next.max(1) - 1), events.get(next)) else { break };
            let pose = match to {
                Some(&(at, _, to)) if next > 0 => {
                    let since = events[next - 1].0.max(at - due.max(1));
                    let share = (tick - since).max(0) as f64 / (at - since) as f64;
                    from.toward(&to, share)
                }
                _ => from,
            };
            out.push(pose);
        }
        Track(out)
    }

    /// Horizontal speed over the second around `tick`, m/s.
    fn speed(&self, tick: i64) -> f64 {
        let (a, b) = (self.at(tick - 30).at, self.at(tick + 30).at);
        ((b[0] - a[0]).powi(2) + (b[2] - a[2]).powi(2)).sqrt() * TICKS / 60.0
    }

    /// The heading turned between two ticks, degrees, unwrapped.
    fn turned(&self, from: i64, to: i64) -> f64 {
        let mut sum = 0.0;
        for tick in from..to {
            let d = heading(self.at(tick + 1).rot) - heading(self.at(tick).rot);
            sum += (d + 540.0).rem_euclid(360.0) - 180.0;
        }
        sum
    }

    /// Velocity over the half second around `tick`, m/s.
    fn velocity(&self, tick: i64) -> [f64; 3] {
        let (a, b) = (self.at(tick - 15).at, self.at(tick + 15).at);
        [0, 1, 2].map(|i| (b[i] - a[i]) * TICKS / 30.0)
    }

    /// The highest speed between the ticks, m/s, in any direction.
    fn top_speed(&self, from: i64, to: i64) -> f64 {
        (from..=to).step_by(5).map(|t| self.velocity(t).iter().map(|v| v * v).sum::<f64>().sqrt()).fold(0.0, f64::max)
    }

    /// The largest change of velocity over half a second between the
    /// ticks, m/s2.
    fn top_acceleration(&self, from: i64, to: i64) -> f64 {
        (from..=to)
            .step_by(5)
            .map(|t| {
                let (a, b) = (self.velocity(t - 15), self.velocity(t + 15));
                (0..3).map(|i| (b[i] - a[i]).powi(2)).sum::<f64>().sqrt() * TICKS / 30.0
            })
            .fold(0.0, f64::max)
    }

    /// The fastest climb over one second within the ticks, m/s.
    fn climb(&self, from: i64, to: i64) -> f64 {
        (from..(to - 60).max(from + 1)).map(|t| (self.at(t + 60).at[1] - self.at(t).at[1]) * TICKS / 60.0).fold(f64::MIN, f64::max)
    }

    /// The last tick up to `until` at which it was away from where it is at
    /// `until` (more than 5 cm or 1 degree): when it settled.
    fn settled(&self, until: i64) -> i64 {
        let rest = self.at(until);
        (0..=until).rev().find(|t| {
            let p = self.at(*t);
            distance(p.at, rest.at) > 0.05 || angle(p.rot, rest.rot) > 1.0
        })
        .map_or(0, |t| t + 1)
    }
}

/// What came of one scenario, for the lines printed.
struct Compared {
    lines: Vec<String>,
}

#[derive(Default)]
struct StateFieldDifference {
    records: usize,
    bytes: usize,
    first: Option<(u32, usize, u8, u8)>,
}

fn ranges_containing<'a>(ranges: &'a [(usize, usize, String)], at: usize) -> Option<&'a str> {
    let before = ranges.partition_point(|(start, _, _)| *start <= at);
    let (_, end, name) = ranges.get(before.checked_sub(1)?)?;
    (at < *end).then_some(name.as_str())
}

/// Names each byte of a state block by the class field, network, or volume
/// it belongs to. The layout's absolute offsets are those written to clients.
pub(crate) fn state_ranges(layout: &sw_core::state::Layout) -> (Vec<(usize, usize, String)>, Vec<(usize, usize, String)>) {
    let mut fields = Vec::new();
    let mut regions = Vec::new();
    for (index, part) in layout.components.iter().enumerate() {
        regions.push((part.at, part.at + part.len, format!("class{}.unmapped", part.class)));
        for (name, at, kind) in layout.fields(index) {
            if part.class == 24 && kind == sw_core::classes::StateKind::Volume {
                // sub_140200600 writes total, temperature, radiation,
                // then thirteen fluid amounts. This only refines labels.
                for (word, value) in ["vol_total", "temp", "rad"].into_iter().enumerate() {
                    let start = at + word * 4;
                    fields.push((start, start + 4, format!("class24.{name}.{value}")));
                }
                for fluid in 0..13 {
                    let start = at + 12 + fluid * 4;
                    fields.push((start, start + 4, format!("class24.{name}.vol_{fluid}")));
                }
            } else {
                fields.push((at, at + kind.size(), format!("class{}.{}", part.class, name)));
            }
        }
    }
    // Diagnostics: `SW_SPLIT_ISLANDS=1` names each word of a fluid
    // island's record (`network.Fluid.total`, `.temp`, `.vol_N`, all
    // islands together) instead of the island.
    let split = std::env::var("SW_SPLIT_ISLANDS").is_ok();
    for (index, island) in layout.islands.iter().enumerate() {
        if split && island.len == 64 && format!("{:?}", island.kind) == "Fluid" {
            for (word, value) in ["total", "temp", "rad"].into_iter().enumerate() {
                regions.push((island.at + word * 4, island.at + word * 4 + 4, format!("network.Fluid.{value}")));
            }
            for fluid in 0..13 {
                let start = island.at + 12 + fluid * 4;
                regions.push((start, start + 4, format!("network.Fluid.vol_{fluid}")));
            }
            continue;
        }
        regions.push((island.at, island.at + island.len, format!("network.{:?}[{index}]", island.kind)));
    }
    for (index, volume) in layout.volumes.iter().enumerate() {
        regions.push((volume.at, volume.at + volume.len, format!("volume.body{}.{:?}[{index}]", volume.body, volume.source)));
    }
    fields.sort_by_key(|range| range.0);
    regions.sort_by_key(|range| range.0);
    (fields, regions)
}

fn state_field_report(
    name: &str,
    snapshots: &[RecordedState],
    history: &[Vec<Vec<u8>>],
    shift_tick: impl Fn(u32) -> i64,
    vehicles: &[Vehicle],
) -> Vec<String> {
    let layouts: Vec<_> = vehicles.iter().map(|vehicle| vehicle.definition.state.as_ref()).collect();
    let ranges: Vec<_> = layouts.iter().map(|layout| layout.map(state_ranges)).collect();
    // Diagnostics: `SW_FLUID_MAP=1` names the island of every fluid slot
    // of the class-24/25 parts and the class-5 engines, at the end.
    if std::env::var("SW_FLUID_MAP").is_ok() {
        for (k, vehicle) in vehicles.iter().enumerate() {
            let (Some(logic), Some(layout)) = (vehicle.logic.as_ref(), layouts[k]) else { continue };
            let fluids = &logic.drive().fluids;
            let island = |s: u32| fluids.slots.get(s as usize).map_or(u32::MAX, |s| s.island);
            for part in &fluids.parts {
                let kind = format!("{:?}", part.kind);
                let kind = kind.split([' ', '{', '(']).next().unwrap_or("");
                let islands: Vec<String> = part.fluid_slots.iter().filter(|s| **s != u32::MAX).map(|s| format!("{s}->{}", island(*s))).collect();
                eprintln!("fluid map {name} body {} component {} {kind} slots {islands:?}", part.body, part.component);
            }
            for c in layout.components.iter().filter(|c| c.class == 5) {
                let islands: Vec<String> = fluids.pipes(c.body as usize, c.component as usize).iter().filter(|s| **s != u32::MAX).map(|s| format!("{s}->{}", island(*s))).collect();
                eprintln!("fluid map {name} body {} component {} Engine slots {islands:?}", c.body, c.component);
            }
        }
    }
    // Diagnostics: `SW_TRACE_FIELDS=a,b` prints, for every tick of ours
    // where one of the named fields (a name ending in `*` takes every
    // field it begins) changed, its new value with the part.
    if let Ok(wanted) = std::env::var("SW_TRACE_FIELDS") {
        for (k, layout) in layouts.iter().enumerate() {
            let (Some(layout), Some((fields, _))) = (layout, ranges[k].as_ref()) else { continue };
            let mut last: Option<&Vec<u8>> = None;
            for (tick, blocks) in history.iter().enumerate() {
                let Some(block) = blocks.get(k) else { continue };
                for (start, end, field) in fields.iter() {
                    let named = |w: &str| w == field || w.strip_suffix('*').is_some_and(|p| field.starts_with(p));
                    if !wanted.split(',').any(named) || last.is_some_and(|l| l.get(*start..*end) == block.get(*start..*end)) {
                        continue;
                    }
                    let Some(bytes) = block.get(*start..*end) else { continue };
                    let part = layout.components.iter().find(|c| c.at <= *start && *start < c.at + c.len).map(|c| (c.body, c.component));
                    eprintln!("field trace {name} vehicle {k} tick {tick} {field}@{start} part {part:?}: {bytes:?}");
                }
                last = Some(block);
            }
        }
    }
    let mut checked = 0usize;
    let mut matched = 0usize;
    let mut ambiguous = 0usize;
    let mut exact = 0usize;
    let mut different_bytes = 0usize;
    let mut identified_other_vehicle = 0usize;
    let first_vehicle_id = vehicles.first().map_or(0, |vehicle| vehicle.id);
    let mut length_examples = Vec::new();
    let mut differences: std::collections::BTreeMap<String, StateFieldDifference> = Default::default();
    let mut step_previous: sw_core::hash::HashMap<usize, (u32, Vec<u8>)> = Default::default();
    let mut step_tally: std::collections::BTreeMap<(String, bool), usize> = Default::default();
    for snapshot in snapshots {
        // An event-45 block of network tick T holds the state after T-1
        // (event 46's holds T's): it is compared with ours one tick
        // earlier. Stepping chips from a 45 block to the next 46 block
        // needs the extra tick (blinker, counter); truth3 596852 -> 581159
        // differing bytes. `SW_STATE_LAG45=0` turns it off.
        let lag45 = i64::from(snapshot.event == 45 && std::env::var("SW_STATE_LAG45").map_or(true, |v| v != "0"));
        let own_tick = shift_tick(snapshot.tick) - lag45;
        let Ok(index) = usize::try_from(own_tick) else { continue };
        let Some(blocks) = history.get(index) else { continue };
        checked += 1;
        if snapshot.vehicle_id.is_some_and(|id| id.checked_sub(first_vehicle_id).is_none_or(|k| k as usize >= blocks.len())) {
            identified_other_vehicle += 1;
            continue;
        }
        let candidates: Vec<usize> = blocks
            .iter()
            .enumerate()
            .filter_map(|(vehicle, block)| {
                let layout = layouts.get(vehicle).copied().flatten()?;
                (state_id_matches_group(snapshot.vehicle_id, vehicle, first_vehicle_id)
                    && block.len() == snapshot.block.len()
                    && layout.block.len() == block.len())
                    .then_some(vehicle)
            })
            .collect();
        if candidates.len() != 1 {
            if candidates.len() > 1 {
                ambiguous += 1;
            } else if length_examples.len() < 3 {
                let sizes = layouts.iter().map(|layout| layout.map_or(0, |layout| layout.block.len())).collect::<Vec<_>>();
                length_examples.push(format!("event {} tick {}: original {} bytes, Rust group layouts {:?}", snapshot.event, snapshot.tick, snapshot.block.len(), sizes));
            }
            continue;
        }
        matched += 1;
        let vehicle = candidates[0];
        let ours = &blocks[vehicle];
        let Some(layout) = layouts[vehicle] else { continue };
        let Some((fields, regions)) = ranges[vehicle].as_ref() else { continue };
        // Diagnostics: `SW_VOLUME_SUMS=1` prints, for each block, the
        // compartments' summed total, temperature, radiation and thirteen
        // fluids as both sides hold them.
        if std::env::var("SW_VOLUME_SUMS").is_ok() {
            let word = |b: &[u8], i: usize| f32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]);
            let sums = |b: &[u8]| {
                layout.volumes.iter().fold([0.0f32; 16], |mut s, v| {
                    for (k, x) in s.iter_mut().enumerate() {
                        *x += word(b, v.at + 4 * k);
                    }
                    s
                })
            };
            eprintln!("physics: volume sums {name} tick {}: {} volume(s), original {:?} ours {:?}", snapshot.tick, layout.volumes.len(), sums(&snapshot.block), sums(ours));
            // Each volume whose total either side holds: total and the
            // largest of its thirteen fluids, original / ours.
            for (n, v) in layout.volumes.iter().enumerate() {
                let one = |b: &[u8]| {
                    let fluids: Vec<f32> = (3..16).map(|k| word(b, v.at + 4 * k)).collect();
                    let (most, amount) = fluids.iter().enumerate().fold((0, 0.0f32), |m, (k, x)| if *x > m.1 { (k, *x) } else { m });
                    (word(b, v.at), most, amount)
                };
                let (o, us) = (one(&snapshot.block), one(ours));
                if o.0 != 0.0 || us.0 != 0.0 {
                    eprintln!("physics: volume sums {name} tick {} volume {n}: original total {:.2} (fluid {} {:.2}), ours {:.2} (fluid {} {:.2})", snapshot.tick, o.0, o.1, o.2, us.0, us.1, us.2);
                }
            }
        }
        let mut record = std::collections::BTreeMap::<String, (usize, (usize, u8, u8))>::new();
        for (at, (&original, &current)) in snapshot.block.iter().zip(ours.iter()).enumerate() {
            if original == current {
                continue;
            }
            let field = ranges_containing(fields, at)
                .or_else(|| ranges_containing(regions, at))
                .map(str::to_owned)
                .unwrap_or_else(|| format!("unmapped.byte[{at}]"));
            let entry = record.entry(field).or_insert((0, (at, original, current)));
            entry.0 += 1;
        }
        if record.is_empty() {
            exact += 1;
            continue;
        }
        // Diagnostics: `SW_FIELD_VALUES=a,b` prints the original's and our
        // value of each named field (as f32) wherever it differs.
        if let Ok(wanted) = std::env::var("SW_FIELD_VALUES") {
            for (start, end, field) in fields.iter().chain(regions.iter()) {
                // A name ending in `*` takes every field it begins.
                let named = |w: &str| w == field || w.strip_suffix('*').is_some_and(|p| field.starts_with(p));
                if !wanted.split(',').any(named) || end - start < 4 || snapshot.block[*start..*end] == ours[*start..*end] {
                    continue;
                }
                // Words that read as small integers (counters, kinds) are
                // shown as integers, the rest as f32.
                let value = |b: &[u8]| {
                    (*start..(*end).min(*start + 64))
                        .step_by(4)
                        .filter(|i| i + 4 <= *end)
                        .map(|i| {
                            let w = [b[i], b[i + 1], b[i + 2], b[i + 3]];
                            let n = u32::from_le_bytes(w);
                            if n < 0x0010_0000 || n > 0xFFF0_0000 { format!("{}", n as i32) } else { format!("{}", f32::from_le_bytes(w)) }
                        })
                        .collect::<Vec<String>>()
                };
                let part = layout.components.iter().find(|c| c.at <= *start && *start < c.at + c.len).map(|c| (c.body, c.component, c.len));
                eprintln!("field value {name} tick {} {field}@{start} part {part:?}: original {:?} ours {:?}", snapshot.tick, value(&snapshot.block), value(ours));
            }
        }
        // Diagnostics: `SW_CHIP_DIFF=1` names, for every microprocessor,
        // the part inside each differing stretch of its state belongs to.
        if std::env::var("SW_CHIP_DIFF").is_ok() {
            let logic = vehicles[vehicle].logic.as_ref();
            let chips = logic.map_or(&[][..], |logic| logic.chips());
            // Which part gives the value an input slot of a microprocessor
            // takes: another microprocessor's output, or some other part.
            let feeder = |kind: usize, place: u32| -> String {
                let Some(logic) = logic else { return String::new() };
                let Some((from, _)) = logic.link_places()[kind].iter().find(|(_, to)| *to == place) else { return "unfed".into() };
                for (k, chip) in chips.iter().enumerate() {
                    let (first, count) = (chip.places()[kind], chip.slot_counts()[kind] as u32);
                    if (first..first + count).contains(from) {
                        return format!("fed by chip{k} slot {}", from - first);
                    }
                }
                let plans = &vehicles[vehicle].definition.component_plans;
                match logic.owner(kind, *from) {
                    Some((b, c)) => {
                        let plan = plans.get(b as usize).and_then(|body| body.get(c as usize));
                        format!("fed by place {from}, body {b} component {c} {:?} at {:?}", plan.map(|p| p.definition.clone()), plan.map(|p| p.position))
                    }
                    None => format!("fed by place {from}"),
                }
            };
            for (k, part) in layout.components.iter().filter(|p| p.class == 37).enumerate() {
                let Some(chip) = chips.get(k) else { continue };
                let mut at = part.at;
                let mut nth = [0u32; 3];
                for (label, len) in chip.state_labels() {
                    let kind = match label.as_str() {
                        "slot bool" => Some(0),
                        "slot number" => Some(1),
                        "slot composite" => Some(2),
                        _ => None,
                    };
                    let label = match kind {
                        Some(kind) => {
                            let place = chip.places()[kind] + nth[kind];
                            nth[kind] += 1;
                            let code = [0, 1, 5][kind];
                            let output = chip.slots().iter().filter(|s| s.kind == code).nth(nth[kind] as usize - 1).is_some_and(|s| s.is_output);
                            if output {
                                format!("{label} {} out", nth[kind] - 1)
                            } else {
                                format!("{label} {} in ({})", nth[kind] - 1, feeder(kind, place))
                            }
                        }
                        None => label,
                    };
                    let (o, c) = (&snapshot.block[at..at + len], &ours[at..at + len]);
                    if o != c {
                        let bytes = o.iter().zip(c).filter(|(a, b)| a != b).count();
                        let word = (0..len / 4).find(|w| o[4 * w..4 * w + 4] != c[4 * w..4 * w + 4]);
                        let show = |b: &[u8]| match (len, word) {
                            (1, _) => format!("{}", b[0]),
                            (5, _) => format!("connected {} value {}", b[0], b[4]),
                            (_, Some(w)) => {
                                let v = [b[4 * w], b[4 * w + 1], b[4 * w + 2], b[4 * w + 3]];
                                format!("w{w} {} ({:08x})", f32::from_le_bytes(v), u32::from_le_bytes(v))
                            }
                            _ => "?".into(),
                        };
                        eprintln!("chip diff {name} tick {} chip{k}@{} {label}: {bytes} byte(s); original {} ours {}", snapshot.tick, part.at, show(o), show(c));
                    }
                    at += len;
                }
                if at != part.at + part.len {
                    eprintln!("chip diff {name}: chip{k} labels cover {} of {} bytes", at - part.at, part.len);
                }
            }
        }
        // Diagnostics: `SW_CHIP_CHECK=1` lets the parts of every
        // microprocessor work once more on the original's own values and
        // names each that then gives other than the original holds: for
        // a part that keeps nothing of its own, a difference in how it
        // computes, whatever the physics.
        if std::env::var("SW_CHIP_CHECK").is_ok() {
            let chips = vehicles[vehicle].logic.as_ref().map_or(&[][..], |logic| logic.chips());
            for (k, part) in layout.components.iter().filter(|p| p.class == 37).enumerate() {
                let Some(chip) = chips.get(k) else { continue };
                let original = &snapshot.block[part.at..part.at + part.len];
                let Some(again) = chip.rework(original) else { continue };
                let mut at = 0;
                for (label, len) in chip.state_labels() {
                    let (o, a) = (&original[at..at + len], &again[at..at + len]);
                    if o != a {
                        let word = (0..len / 4).find(|w| o[4 * w..4 * w + 4] != a[4 * w..4 * w + 4]);
                        let show = |b: &[u8]| match (len, word) {
                            (1, _) => format!("{}", b[0]),
                            (_, Some(w)) => {
                                let v = [b[4 * w], b[4 * w + 1], b[4 * w + 2], b[4 * w + 3]];
                                format!("w{w} {} ({:08x})", f32::from_le_bytes(v), u32::from_le_bytes(v))
                            }
                            _ => "?".into(),
                        };
                        eprintln!("chip check {name} tick {} chip{k}@{} {label}: original {} again {}", snapshot.tick, part.at, show(o), show(a));
                        // The whole part, value by value, when it is small.
                        let owner = label.split(' ').next().unwrap_or("");
                        let mut from = 0;
                        let mut whole = Vec::new();
                        for (other, other_len) in chip.state_labels() {
                            if other.split(' ').next() == Some(owner) && other_len <= 8 {
                                let o = &original[from..from + other_len];
                                whole.push(if other_len == 1 { format!("{}", o[0]) } else { format!("{:08x}", u32::from_le_bytes([o[0], o[1], o[2], o[3]])) });
                            }
                            from += other_len;
                        }
                        eprintln!("chip check {name} tick {} chip{k} {owner} original values {}", snapshot.tick, whole.join(" "));
                    }
                    at += len;
                }
            }
        }
        // Diagnostics: `SW_CHIP_STEP=1` takes two blocks of the same
        // vehicle a few ticks apart and, for each inner part whose inputs
        // are the same in both, lets it work that many ticks from the
        // first: what it then holds should be the second.
        if std::env::var("SW_CHIP_STEP").is_ok() {
            let chips = vehicles[vehicle].logic.as_ref().map_or(&[][..], |logic| logic.chips());
            let at = snapshot.tick - lag45 as u32;
            if let Some((tick, earlier)) = step_previous.get(&vehicle).filter(|(tick, _)| at > *tick && at - *tick <= 30) {
                let gap = (at - tick) as usize;
                for (k, part) in layout.components.iter().filter(|p| p.class == 37).enumerate() {
                    let Some(chip) = chips.get(k) else { continue };
                    let (before, after) = (&earlier[part.at..part.at + part.len], &snapshot.block[part.at..part.at + part.len]);
                    let Some(again) = chip.rework_times(before, gap) else { continue };
                    let labels = chip.state_labels();
                    let mut spans: std::collections::BTreeMap<String, Vec<(usize, usize, bool)>> = Default::default();
                    let mut at = 0;
                    for (label, len) in &labels {
                        let mut words = label.split(' ');
                        let owner = words.next().unwrap_or("").to_owned();
                        let input = label.rsplit(' ').next().is_some_and(|n| n.starts_with("in"));
                        if owner.starts_with("part") {
                            spans.entry(owner).or_default().push((at, *len, input));
                        }
                        at += len;
                    }
                    for (owner, fields) in spans {
                        if fields.iter().any(|&(at, len, input)| input && before[at..at + len] != after[at..at + len]) {
                            continue;
                        }
                        let kind = labels.iter().find(|(l, _)| l.split(' ').next() == Some(owner.as_str())).map(|(l, _)| l.split(' ').nth(1).unwrap_or("").to_owned()).unwrap_or_default();
                        let kind = kind.split(['{', ' ']).next().unwrap_or("").to_owned();
                        let bad: Vec<String> = fields
                            .iter()
                            .filter(|&&(at, len, input)| !input && again[at..at + len] != after[at..at + len])
                            .map(|&(at, len, _)| format!("@{at}: {:02x?} / {:02x?}", &after[at..at + len.min(8)], &again[at..at + len.min(8)]))
                            .collect();
                        *step_tally.entry((kind.clone(), bad.is_empty())).or_default() += 1;
                        if !bad.is_empty() {
                            eprintln!("chip step {name} tick {tick}+{gap} chip{k} {owner} {kind}: original / ours {}", bad.join(", "));
                        }
                    }
                }
            }
            step_previous.insert(vehicle, (at, snapshot.block.clone()));
        }
        if std::env::var("SW_CHIP_DIFF").is_ok() && snapshot.tick == snapshots[0].tick {
            if let Some(logic) = vehicles[vehicle].logic.as_ref() {
                eprintln!("chip diff {name}: {} loose link(s): {:?}", logic.loose_links, logic.loose);
            }
        }
        for (field, (bytes, first)) in record {
            different_bytes += bytes;
            let total = differences.entry(field).or_default();
            total.records += 1;
            total.bytes += bytes;
            total.first.get_or_insert((snapshot.tick, first.0, first.1, first.2));
        }
        debug_assert_eq!(snapshot.block.len(), layout.block.len());
    }
    for ((kind, same), count) in &step_tally {
        eprintln!("chip step {name}: {kind} {} {count}", if *same { "as the original" } else { "other" });
    }
    let mut lines = vec![format!(
        "state diff {name}: {} recorded block(s), {checked} aligned, {matched} uniquely matched to a group, {ambiguous} ambiguous, {identified_other_vehicle} identified other-group block(s) skipped, {exact} byte-exact, {different_bytes} differing byte(s)",
        snapshots.len(),
    )];
    for example in length_examples {
        lines.push(format!("state field {name}: {example}"));
    }
    let mut ranked: Vec<_> = differences.into_iter().collect();
    ranked.sort_by(|a, b| b.1.bytes.cmp(&a.1.bytes).then_with(|| a.0.cmp(&b.0)));
    for (field, difference) in ranked {
        let (tick, at, original, current) = difference.first.unwrap();
        lines.push(format!(
            "state field {name} {field}: {} differing byte(s) across {} block(s); first tick {tick}, byte {at}: {original:02x} / {current:02x}",
            difference.bytes, difference.records
        ));
    }
    lines
}

/// Diagnostics: `SW_WHEEL_TRACE=n` prints, every n ticks of a replay, the
/// reference pose and each class-41 wheel's ray distance, suspension
/// offset, spin and steering, and the torque islands' speeds.
/// Diagnostics: `SW_JOINT_TRACE=n` prints, every n ticks, each slider
/// joint of the vehicle: its input, what the motor took of it, where the
/// world has it, its output, the command and its electricity.
fn joint_trace(name: &str, tick: u32, vehicle: &Vehicle, physics: &Physics, pose: &Pose, elements: &[Element]) {
    let Some(every) = std::env::var("SW_JOINT_TRACE").ok().and_then(|v| v.parse::<u32>().ok()) else { return };
    if every == 0 || tick % every != 0 {
        return;
    }
    let (pitch, roll) = attitude(pose.rot);
    let element = |k: usize| elements.get(k).and_then(|(_, p)| p.as_ref()).map_or(String::new(), |p| format!("{:.3} {:.3} {:.3}", p.at[0], p.at[1], p.at[2]));
    eprintln!(
        "physics: joint {name} {tick}: at {} heading {:.2} pitch {:.2} roll {:.2}; element 28 at {}; ropes {:.2?}",
        place(pose.at),
        heading(pose.rot),
        pitch,
        roll,
        element(28),
        physics.ropes_of(vehicle.id)
    );
    let Some(logic) = vehicle.logic.as_ref() else { return };
    let drive = logic.drive();
    let (_, numbers, _) = logic.values();
    for (k, j) in drive.joints.iter().enumerate() {
        if j.params.motion != sw_core::joint::Motion::Slider {
            continue;
        }
        eprintln!(
            "physics: joint {name} {tick}: #{k} {:?} pair {} in {:.4} axis {:.4} at {:.4} out {:.4} command ({} {:.1} {:.4}) power {:.3} wake {}",
            j.params.mode,
            j.pair,
            numbers.get(j.input as usize).copied().unwrap_or(f32::NAN),
            j.state.axis_value,
            j.state.reading,
            j.state.output,
            j.state.command.on,
            j.state.command.strength,
            j.state.command.target,
            drive.power.level(j.electric),
            j.wake
        );
    }
}

/// Diagnostics: `SW_GROUP_TRACE=n` prints, every n network ticks (the
/// recording's), where each vehicle of the spawn is, as
/// `tools/vehicle_states.py` prints the original's `motion` lines.
fn group_trace(name: &str, tick: u32, vehicles: &[Vehicle], physics: &Physics) {
    let Some(every) = std::env::var("SW_GROUP_TRACE").ok().and_then(|v| v.parse::<u32>().ok()) else { return };
    if every == 0 || tick % every != 0 {
        return;
    }
    for v in vehicles {
        let Some(pose) = reference(&v.motion(tick, v.definition.moving_parts)) else { continue };
        let (pitch, roll) = attitude(pose.rot);
        eprintln!("physics: group {name} {tick}: vehicle {} at {} heading {:.2} pitch {:.2} roll {:.2}", v.id, place(pose.at), heading(pose.rot), pitch, roll);
        if tick == every {
            eprintln!("physics: group {name}: vehicle {} bodies {:?} kg {:.0?}", v.id, v.definition.body_ids, v.definition.body_masses);
        }
    }
    for rope in physics.ropes_described() {
        eprintln!("physics: group {name} {tick}: {}", rope.split(" nodes ").next().unwrap_or(""));
    }
}

/// The scene's vehicles as message 18 tells them, a line each: tick, id,
/// reference body, its place and then the others' in its frame.
fn told_bodies(vehicles: &[Vehicle], tick: u32) -> String {
    let numbers = |q: &[f32; 4], at: [f64; 3]| format!(" {} {} {} {} {} {} {}", q[0], q[1], q[2], q[3], at[0], at[1], at[2]);
    let mut text = String::new();
    for told in vehicles.iter().filter_map(|v| v.motion_poses(0, &[]).told(v.id)) {
        text += &format!("told {tick} {} {}{}", told.vehicle_id, told.reference, numbers(&told.place.0, told.place.1));
        told.others.iter().for_each(|(q, at)| text += &numbers(q, at.map(f64::from)));
        text.push('\n');
    }
    text
}

fn wheel_trace(name: &str, tick: u32, vehicle: &Vehicle, physics: &Physics, pose: &Pose, elements: &[Element]) {
    joint_trace(name, tick, vehicle, physics, pose, elements);
    let Some(every) = std::env::var("SW_WHEEL_TRACE").ok().and_then(|v| v.parse::<u32>().ok()) else { return };
    if every == 0 || tick % every != 0 {
        return;
    }
    // What carries it besides its wheels: the contacts' impulses of the
    // last step (N s), and the masses its forces are bounded by.
    let touch = physics.touching(vehicle.id);
    let pushed = touch.iter().fold([0.0; 3], |sum, (_, _, i, _)| [0, 1, 2].map(|k| sum[k] + i[k]));
    eprintln!(
        "wheels {name} {tick}: masses (M, piece, world) {:.1?}; {} contact(s), impulse {:.2?}; ropes (hooks, length, kg) {:.2?}",
        physics.masses(vehicle.id),
        touch.len(),
        pushed,
        physics.ropes_of(vehicle.id)
    );
    let shown: Vec<String> = elements
        .iter()
        .skip(1)
        .filter_map(|(_, p)| p.as_ref())
        .map(|p| format!("[{:.3} {:.3} {:.3} {:.3} @ {:.3} {:.3} {:.3}]", p.rot[0], p.rot[1], p.rot[2], p.rot[3], p.at[0], p.at[1], p.at[2]))
        .collect();
    eprintln!("wheels {name} {tick}: elements {}", shown.join(" "));
    let Some(logic) = vehicle.logic.as_ref() else { return };
    let drive = logic.drive();
    let wheels: Vec<String> = drive
        .wheels
        .iter()
        .map(|w| format!("({:.3} {:.3} {:.3} {:.3})", w.state.hit_distance, w.state.suspension_offset, w.state.rotation_speed, w.state.steering_rotation))
        .collect();
    let islands: Vec<String> = drive.net.islands.iter().map(|i| format!("{:.3}", i.rps)).collect();
    // What the drive pushed with in the last tick (N, world) and where
    // (world, from the reference body's centre).
    let pushes: Vec<String> = drive
        .pushes()
        .iter()
        .map(|p| format!("[{:.0} {:.0} {:.0} @ {:.2} {:.2} {:.2}]", p.force[0], p.force[1], p.force[2], p.at[0] - pose.at[0], p.at[1] - pose.at[1], p.at[2] - pose.at[2]))
        .collect();
    eprintln!("wheels {name} {tick}: spins {:.3?}; pushes {}", physics.spins(vehicle.id).first().map(|s| s.0), pushes.join(" "));
    let (pitch, roll) = attitude(pose.rot);
    eprintln!(
        "wheels {name} {tick}: at {} heading {:.2} pitch {:.2} roll {:.2}; wheels {}; islands {}",
        place(pose.at),
        heading(pose.rot),
        pitch,
        roll,
        wheels.join(" "),
        islands.join(" ")
    );
}

fn seconds(tick: i64) -> f64 {
    tick as f64 / TICKS
}

fn place(p: [f64; 3]) -> String {
    format!("({:.2}, {:.2}, {:.2})", p[0], p[1], p[2])
}

/// The sea a scenario is floated on when `waves`: the waves of the least
/// breeze the original's weather gives (event 138's values with the weather
/// calm), from a world seed of ours (the recordings do not say theirs, so
/// the waves are alike, not the same).
const LEAST_BREEZE: [f32; 3] = [0.0, 0.07, 5.0e-5];
const WAVE_SEED: u32 = 29_718;
/// Which way the wind blows along event 138's vector: 1 toward it, -1
/// from it (for fitting; `floating_in_the_recorded_weather`).
static WIND_SIGN: std::sync::atomic::AtomicI32 = std::sync::atomic::AtomicI32::new(1);
thread_local! {
    /// How far the sea's clock is ahead of the replay's tick: 0, or with
    /// `SW_WAVE_CLOCK=recorded` up to the original's network tick of the
    /// scene, so that the sea is the one the original and its clients had
    /// at that moment (`weather_waves.md` 2.3: both run the waves on the
    /// network tick, from the world's seed, which is the recordings').
    static WAVE_CLOCK: std::cell::Cell<i64> = const { std::cell::Cell::new(0) };
}

/// The waves the original told its clients (event 138) in a recording, by
/// its tick: those whose amplitude is the game's 5e-5 (the capture also
/// holds a few events read before they were filled in).
fn recorded_waves(truth: &Truth) -> Vec<(u32, [f32; 3])> {
    truth
        .said
        .iter()
        .filter_map(|(t, s)| match s {
            Said::Waves(w) if (w[2] - 5.0e-5).abs() < 1.0e-7 && w[0].is_finite() && w[1].is_finite() => Some((*t, [w[0] as f32, w[1] as f32, w[2] as f32])),
            _ => None,
        })
        .collect()
}

/// A vehicle file: under the game's rom, or - for one from beside the game
/// folder (`rom/../..`) - next to the trajectory files by its name. The
/// vehicles the original's spawn cuts it into, the first body's first:
/// the recorded events 129 are those of that one.
/// The tiles of a scene's world: those its trajectory names (the tiles
/// within two of the spawn), and the rest of the world's from
/// `world_tiles.txt` (lines `tile X Y FILE`: every `init_tile` the original
/// sent in a recording of its world, 1060 tiles; `client-20261121-070825`,
/// whose near tiles are those of the 11-17 recordings) - from the folder
/// of `SW_TRUTH` when it holds one, else `tests/data`. The sea floor takes
/// its height from every island tile within 16 grid units, 4 km
/// (`sea_floor.md` 0): with the near tiles only, a floor that an island
/// three or four tiles away lifts to -210 m was the open sea's -300 m here
/// (the server has the whole world's list, `World::tiles`).
fn world_tiles(truth: &Truth) -> Vec<(i32, i32, String)> {
    static WORLD: std::sync::OnceLock<Vec<(i32, i32, String)>> = std::sync::OnceLock::new();
    let world = WORLD.get_or_init(|| {
        let beside = std::env::var("SW_TRUTH").ok().map(|folder| Path::new(&folder).join("world_tiles.txt")).filter(|p| p.is_file());
        let path = beside.unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/world_tiles.txt"));
        let Ok(text) = std::fs::read_to_string(path) else { return Vec::new() };
        text.lines()
            .filter_map(|line| {
                let words: Vec<&str> = line.split_whitespace().collect();
                match words[..] {
                    ["tile", x, y, name] => Some((x.parse().ok()?, y.parse().ok()?, name.to_owned())),
                    _ => None,
                }
            })
            .collect()
    });
    let mut tiles = truth.tiles.clone();
    let named: sw_core::hash::HashSet<(i32, i32)> = tiles.iter().map(|(x, y, _)| (*x, *y)).collect();
    tiles.extend(world.iter().filter(|(x, y, _)| !named.contains(&(*x, *y))).cloned());
    tiles
}

/// Whether the recordings are of today's version (`SW_TRUTH_VERSION=1.15.33`)
/// and not of v1.15.26 and 27.
fn of_today() -> bool {
    std::env::var("SW_TRUTH_VERSION").is_ok_and(|v| v == "1.15.33")
}

/// The game's component definitions as the recorded version had them.
/// v1.15.33 changed four, the compressed gas tanks: with their new surfaces
/// they displace water, and a rocket that sank at 16 m/s hangs in the sea.
/// The older files, `<name>.xml`, are taken from `SW_OLD_DEFINITIONS`.
fn definitions(rom: impl AsRef<Path>) -> sw_core::definition::Catalog {
    let mut catalog = sw_core::definition::Catalog::new(rom.as_ref().join("data/definitions"));
    let older = std::env::var("SW_OLD_DEFINITIONS").ok().filter(|_| !of_today()).and_then(|folder| std::fs::read_dir(folder).ok());
    for path in older.into_iter().flatten().flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "xml")) {
        let Some(name) = path.file_stem().and_then(|n| n.to_str()) else { continue };
        let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        catalog.insert(name, sw_core::definition::ComponentDefinition::parse(&text).unwrap_or_else(|e| panic!("{name}: {e}")));
    }
    catalog
}

fn vehicle_file(file: &str, rom: &Path, beside: &Path) -> Result<Vec<Definition>, String> {
    let text = vehicle_text(file, rom, beside)?;
    let mut catalog = definitions(rom);
    Definition::cut(&text, Some(&mut catalog))
}

/// The text of a vehicle file, found as [`vehicle_file`] finds it.
fn vehicle_text(file: &str, rom: &Path, beside: &Path) -> Result<String, String> {
    let mut path = rom.join(file);
    if !path.is_file() {
        path = beside_file(file, beside);
    }
    Ok(String::from_utf8_lossy(&std::fs::read(&path).map_err(|e| format!("{}: {e}", path.display()))?).into_owned())
}

/// A vehicle file from beside the trajectory files: by its path with
/// its slashes written `__` (two missions may have a `vehicle_81.xml`
/// each), or else by its name.
fn beside_file(file: &str, beside: &Path) -> std::path::PathBuf {
    let flat = beside.join(file.replace('/', "__"));
    if flat.is_file() {
        return flat;
    }
    beside.join(Path::new(file).file_name().unwrap_or_default())
}

/// The bodies of the first vehicle a vehicle file is cut into, as
/// `sw_core::mass::weigh` has them.
fn weighed_file(file: &str, rom: &Path, beside: &Path) -> Result<Vec<sw_core::mass::BodyMass>, String> {
    let text = first_text(file, rom, beside)?;
    let mut catalog = definitions(rom);
    sw_core::mass::weigh(&sw_core::blueprint::Blueprint::parse(&text)?, &mut catalog)
}

/// The document of the first vehicle a vehicle file is cut into.
fn first_text(file: &str, rom: &Path, beside: &Path) -> Result<String, String> {
    let text = vehicle_text(file, rom, beside)?;
    let mut catalog = definitions(rom);
    let plan = sw_core::blueprint::Blueprint::parse(&text)?;
    let cut = sw_core::cut::Cut::of(&plan, &mut catalog);
    if cut.count <= 1 {
        return Ok(text);
    }
    Ok(cut.documents(&text)?.swap_remove(0))
}

/// The wind the parts feel - wings, rotors, propellers, jets, parachutes
/// take it from the weather (`Surroundings::sensing`), the skin from
/// [`Physics::set_wind`] - made the recording's: without the game's noise
/// (no recorded clock) the weather is calm, while the original's body wind
/// (`body+5248`, `read_aero.md` 3) is the one every user of the body takes,
/// `100 v139 air(y)` near the scene's point. The menu's overrides give a
/// field whose wind is exactly that: `flat(direction, strength) = v139`.
/// With the noise the weather field itself is the recording's.
fn recorded_wind_for_parts(physics: &mut Physics, told: [f32; 2]) {
    let weather = &mut physics.board_mut().weather;
    // Diagnostics: `SW_PARTS_CALM=1` leaves the parts in the calm.
    if weather.has_noise() || std::env::var("SW_PARTS_CALM").is_ok() {
        return;
    }
    let length = (told[0] * told[0] + told[1] * told[1]).sqrt();
    weather.override_wind = true;
    weather.override_weather = true;
    // `flat`: (-sin d, cos d) * (strength 0.3999 + 0.0001).
    weather.direction = (-told[0]).atan2(told[1]);
    weather.wind = ((length - 0.0001) / 0.3999).max(0.0);
    weather.wind_target = weather.wind;
}

/// Whether the original ran the recording's vehicle with infinite
/// batteries. Its `setting` line (message 7's GameSettings) says so for
/// the aircraft recordings, yet their batteries drain: `charge` of every
/// battery's electric slot (`electric_a` + 8, `comp+592`) falls from block
/// to block (`truth-air4` `air_coaxial` 0.683 to 0.026). With the setting
/// the original's simulation cannot do that: `consume` (`sub_140203BB0`),
/// the only way a part draws, returns 1 without drawing when `S+0x33`
/// (`infinite_batteries`, `sub_1401B1430`) is set, and these vehicles have
/// nothing else that draws. So a recorded charge that changes overrules
/// the line: the vehicle ran on its batteries. Why message 7 said
/// otherwise is not known.
fn ran_on_infinite_batteries(truth: &Truth, definition: &Definition) -> bool {
    if !truth.infinite_batteries {
        return false;
    }
    let Some(layout) = definition.state.as_ref() else { return true };
    let blocks: Vec<&[u8]> = truth.states.iter().map(|s| s.block.as_slice()).filter(|b| b.len() == layout.block.len()).collect();
    let charge = |block: &[u8], at: usize| block.get(at..at + 4).map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]));
    for (p, part) in layout.components.iter().enumerate() {
        if part.class != 31 {
            continue;
        }
        let Some((at, _)) = layout.field(p, "electric_a") else { continue };
        let mut seen = blocks.iter().filter_map(|b| charge(b, at + 8));
        if let Some(first) = seen.next() {
            if seen.any(|c| c.to_bits() != first.to_bits()) {
                return false;
            }
        }
    }
    true
}

/// How many ticks after its stamp a recorded input reached the original
/// (the way there and the original's queue). Measured, not read: with 14
/// the starter boat keeps to the original's track for a whole drive (0.27
/// and 0.18 m apart in the mean of two), the sailboat to 0.06 m, a tractor
/// on open ground to 0.5 m; with 0 it is 6.7, 2.5, 0.33 and 1.8 m, and with
/// 10 or with 16 more than with 14 in all four.
const INPUT_LAG: i64 = 14;

/// The states whose changes alone were recorded, each change applied to
/// the state before it and the first to `blocks`, what each vehicle of the
/// group had at its load, which every client works out itself: here ours.
fn from_changes(truth: &Truth, mut blocks: Vec<Vec<u8>>) -> Vec<RecordedState> {
    let mut states = truth.states.clone();
    for change in &truth.changes {
        let group = change.vehicle_id.and_then(|id| id.checked_sub(truth.vehicle)).map_or(usize::MAX, |k| k as usize);
        let Some(block) = blocks.get_mut(group) else { continue };
        if let Some(after) = sw_proto::delta::apply(block, &change.block) {
            block.clone_from(&after);
            states.push(RecordedState { block: after, ..change.clone() });
        }
    }
    states.sort_by_key(|s| s.tick);
    states
}

/// How many units each solid rocket of the recording's vehicle `group` was
/// filled with (`r_island`, the u32 at 4), from the first state recorded of
/// it. A spawn that pays gets what the tile's store has (`sub_1404E45B0`,
/// `Sessions::fill_from_stock`), but every rocket recorded so far was full,
/// those of the fire scenes too (75 groups of vehicles; the space rocket's
/// 3780000 twice, the missiles' 140000), with nothing burnt. Their fuel
/// weighs: 8.5 kN on a boat of 2.2 t.
fn rocket_fuel(truth: &Truth, layout: &sw_core::state::Layout, group: usize) -> Option<Vec<u32>> {
    let state = truth.states.iter().find(|s| s.block.len() == layout.block.len() && state_id_matches_group(s.vehicle_id, group, truth.vehicle))?;
    let rockets = layout.islands.iter().filter(|i| i.kind == sw_core::state::Network::Rocket);
    rockets.map(|i| state.block.get(i.at + 4..i.at + 8).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))).collect()
}

/// The weapons' world settings the original ran with, as the session
/// hands them to every vehicle's logic each tick: `infinite_ammo` (a
/// breech fed from a belt leaves the belt its round, `sub_14033E2B0`),
/// `ceasefire`, and the host's part of the weapon tick (the recordings are
/// of a dedicated server, the host). It gets the fuel of its solid rockets
/// too ([`rocket_fuel`]), and its state, as a spawn gives it one
/// (`World::spawn_group`): the weapons have their rounds from there, and
/// rounds weigh.
fn armed(vehicle: &mut Vehicle, truth: &Truth) {
    let group = vehicle.id.checked_sub(truth.vehicle).map_or(usize::MAX, |k| k as usize);
    let fuel = vehicle.definition.state.as_ref().and_then(|layout| rocket_fuel(truth, layout, group));
    if let Some(logic) = vehicle.logic.as_mut() {
        for (island, capacity) in logic.drive_mut().islands.iter_mut().zip(fuel.into_iter().flatten()) {
            island.fuel_capacity = capacity;
        }
        logic.set_infinite_ammo(truth.infinite_ammo.unwrap_or(true));
        logic.set_weapon_fire_gates(truth.ceasefire.unwrap_or(true), false);
        logic.set_weapon_host(true);
        // The recordings are v1.15.26's and 27's, which let less water
        // through a door; `SW_TRUTH_VERSION=1.15.33` for one of today's.
        if !of_today() {
            logic.flood_as_before();
        }
    }
    vehicle.state = vehicle.definition.state.clone().map(|layout| crate::vehicle::VehicleState::new(layout, vehicle.logic.as_ref()));
}

fn placed(mut definition: Definition, spawn: &[f64], id: u32, infinite_batteries: bool) -> Vehicle {
    let mut logic = definition.logic.take();
    if infinite_batteries {
        logic.iter_mut().for_each(|l| l.set_infinite_batteries(true));
    }
    let matrix: [f32; 16] = std::array::from_fn(|i| spawn[i] as f32);
    let transform = Transform { pos: [spawn[12], spawn[13], spawn[14]], rot: quaternion(&matrix) };
    Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(id) }
}

/// The event 129 this server would send of `vehicle` now: under Bullet
/// with the poses of its ray-cast wheels' balls, as [`Physics::step`] sends
/// it (`read_wheels.md` 1.4).
fn sent(vehicle: &Vehicle, physics: &Physics, tick: u32) -> Event {
    vehicle.at_rest_with_wheel_poses(tick, &physics.wheel_frames(vehicle.id))
}

/// The elements of one of our events as the original's are read.
fn elements_of(event: &Event) -> Vec<Element> {
    let Event::SetVehicleBodyMotionState { bodies, .. } = event else { return Vec::new() };
    bodies
        .iter()
        .map(|b| match b {
            BodyMotion::Absolute { rotation, position } => (1, Some(Pose { at: *position, rot: *rotation })),
            BodyMotion::Relative { rotation, position } => (2, Some(Pose { at: position.map(f64::from), rot: *rotation })),
            BodyMotion::Unchanged { kind } => (*kind, None),
        })
        .collect()
}

/// Runs a scenario in our physics and holds it against the original's.
/// Our ticks are counted from the spawn of the scenario's vehicle; a
/// vehicle spawned before it (`other=`) is given as long to settle first as
/// it had in the original.
/// With `skin` the water's and the air's forces on the hull's faces
/// (`sw_core::skin`) are on.
fn compare(truth: &Truth, rom: &Path, beside: &Path, waves: bool, skin: bool) -> Result<Compared, String> {
    compare_inner(truth, rom, beside, waves, skin, false)
}

/// Clock at a recorded network tick. A date rollover needs a new clock
/// snapshot; the trajectory currently carries only the initial one.
fn clock_at(anchor: Option<(u32, Clock)>, network_tick: u32) -> Option<Clock> {
    let (anchor_tick, mut clock) = anchor?;
    let difference = i64::from(network_tick) - i64::from(anchor_tick);
    let elapsed = i64::from(clock.elapsed) + difference;
    let day_tick = i64::from(clock.day_tick) + difference;
    if !(0..=i64::from(u32::MAX)).contains(&elapsed) || !(0..=i64::from(clock.day_ticks)).contains(&day_tick) {
        return None;
    }
    clock.elapsed = elapsed as u32;
    clock.day_tick = day_tick as u32;
    Some(clock)
}

/// The bodies' wind of our own weather at the recording's clock
/// (`Space::set_weather`): each body samples it at its frame, as the
/// original's `sub_1403CBAE0` does, instead of one flat wind from event
/// 139 (sampled where the original's scene stands). It needs the
/// recording's clock and the game's noise; the menu's sliders the
/// recording moved go in at their ticks (stepping off and the targets; all
/// three 0 is the capture's way back to the calm, stepping on).
/// `SW_BODY_WIND=0` keeps the flat wind.
struct BodyWeather {
    weather: Weather,
    anchor: (u32, Clock),
    /// The sliders: the recorded tick, rain, fog, wind.
    sliders: Vec<(u32, [f32; 3])>,
    next: usize,
    /// The recorded tick the weather last stepped to.
    at: u32,
}

impl BodyWeather {
    fn new(truth: &Truth, rom: &Path, start: u32) -> Option<BodyWeather> {
        if std::env::var("SW_BODY_WIND").is_ok_and(|v| v == "0") {
            return None;
        }
        let anchor = truth.clock?;
        let noise = Noise::load(rom).ok()?;
        let mut sliders: Vec<(u32, [f32; 3])> =
            truth.inputs.iter().filter_map(|(t, i)| if let Input::Weather(w) = i { Some((*t, w.map(|v| v as f32))) } else { None }).collect();
        sliders.sort_by_key(|(t, _)| *t);
        // From the first slider before the start (their values close in
        // at 1 % a tick), else from the start.
        let from = sliders.first().map_or(start, |(t, _)| (*t).min(start));
        let mut body = BodyWeather { weather: Weather::new(Some(Arc::new(noise))), anchor, sliders, next: 0, at: from };
        body.weather.tick(clock_at(Some(anchor), from)?);
        body.step_to(start);
        Some(body)
    }

    /// The weather's ticks up to the recorded tick `to`.
    fn step_to(&mut self, to: u32) {
        while self.at < to {
            self.at += 1;
            while let Some(&(_, [rain, fog, wind])) = self.sliders.get(self.next).filter(|(t, _)| *t <= self.at) {
                self.weather.override_weather = [rain, fog, wind] != [0.0; 3];
                self.weather.set_targets(rain, fog, wind);
                self.next += 1;
            }
            if let Some(clock) = clock_at(Some(self.anchor), self.at) {
                self.weather.tick(clock);
            }
        }
    }
}

fn sensor_clock(clock: Clock) -> sw_core::logic::sensor::Clock {
    sw_core::logic::sensor::Clock {
        time_of_day: clock.day_tick,
        day_ticks: clock.day_ticks,
        elapsed: clock.elapsed,
    }
}

fn compare_inner(truth: &Truth, rom: &Path, beside: &Path, waves: bool, skin: bool, compare_states: bool) -> Result<Compared, String> {
    // Diagnostics: `SW_AIR_FACES=0|1` turns the air on the hull's faces
    // off or on for the comparison.
    if let Ok(v) = std::env::var("SW_AIR_FACES") {
        sw_core::skin::FIT_AIR_FACES.store(v == "1", std::sync::atomic::Ordering::Relaxed);
    }
    // `SW_OFF=keel_plate,sail_corners,..`: forces left out of the
    // comparison, one at a time to find which makes a difference
    // (`sw_core::space::backend::OFF_NAMES`).
    if let Ok(v) = std::env::var("SW_OFF") {
        let bits = v.split(',').filter_map(|n| sw_core::space::backend::OFF_NAMES.iter().find(|(name, _)| *name == n.trim()).map(|(_, b)| *b)).fold(0, |a, b| a | b);
        sw_core::space::backend::FORCES_OFF.store(bits, std::sync::atomic::Ordering::Relaxed);
    }
    // `SW_BULLET_RATE=60|120|180`: Bullet's sub-steps for the comparison.
    // `180,1800:120,2700:60` changes them at those ticks of the recording,
    // as the original does by itself when it is slow (`physics::Pace`).
    let rates = std::env::var("SW_BULLET_RATE").unwrap_or_default();
    if let Some(rate) = rates.split(',').next().and_then(|v| v.parse().ok()) {
        sw_core::space::backend::BULLET_RATE.store(rate, std::sync::atomic::Ordering::Relaxed);
    }
    let rates: Vec<(u32, u32)> = rates.split(',').filter_map(|v| v.split_once(':')).filter_map(|(at, rate)| Some((at.parse().ok()?, rate.parse().ok()?))).collect();
    let mut physics = Physics::new(Some(rom.to_path_buf()), world_tiles(&truth));
    if let Some(infinite) = truth.infinite_fuel {
        physics.board_mut().rules.infinite_fuel = infinite;
    }
    let recorded_base = if compare_states { truth.load_tick.unwrap_or(truth.spawn_tick) } else { truth.spawn_tick };
    let weather_anchor = if compare_states { truth.clock } else { None };
    if weather_anchor.is_some()
        && (clock_at(weather_anchor, recorded_base).is_none() || clock_at(weather_anchor, truth.end_tick).is_none())
    {
        return Err(format!("{}: recorded weather clock needs another snapshot after a day rollover", truth.name));
    }
    if weather_anchor.is_some() {
        let noise = Noise::load(rom)?;
        physics.board_mut().weather = Weather::new(Some(Arc::new(noise)));
    }
    // The recorded tick of our tick 0: the state comparison counts from
    // the load; the motion's from its first event (our tick 1, give or
    // take the shift found below, which the weather does not feel).
    let first_motion_tick = truth.motion.first().map_or(0, |m| m.0);
    let recorded_zero = if compare_states { recorded_base } else { first_motion_tick.saturating_sub(1) };
    let mut body_weather = BodyWeather::new(truth, rom, recorded_zero);
    if let Some(body) = &body_weather {
        physics.set_weather(Some(&body.weather));
    }
    // The waves: what the original told its clients (event 138) when the
    // recording has it, from the tick it was told (counted from the first
    // motion, without the shift found below); else the least breeze.
    let first_motion = i64::from(truth.motion.first().map_or(0, |m| m.0));
    let wave_origin = if compare_states { i64::from(recorded_base) } else { first_motion };
    let wave_offset = if compare_states { 0 } else { 1 };
    let plan: Vec<(i64, [f32; 3])> = recorded_waves(truth).into_iter().map(|(t, w)| (i64::from(t) - wave_origin + wave_offset, w)).collect();
    let params = move |tick: u32| -> [f32; 3] {
        let base = i64::from(tick);
        plan.iter().take_while(|(t, _)| *t <= base).last().or(plan.first()).map_or(LEAST_BREEZE, |(_, w)| *w)
    };
    if waves {
        physics.set_sea(WAVE_SEED, params(0));
    }
    physics.set_skin_forces(skin);
    let mut vehicles = Vec::new();
    let mut clock = 0u32;
    // The batteries the original ran on (`ran_on_infinite_batteries`).
    let infinite_batteries = {
        let main = vehicle_file(&truth.file, rom, beside)?;
        main.first().map_or(truth.infinite_batteries, |definition| ran_on_infinite_batteries(truth, definition))
    };
    if let Some((file, spawned, matrix)) = &truth.other {
        let other_base = if compare_states { truth.other_load_tick.unwrap_or(*spawned) } else { *spawned };
        if let Some(weather_clock) = clock_at(weather_anchor, other_base) {
            physics.board_mut().weather.tick(weather_clock);
        }
        for (n, definition) in vehicle_file(file, rom, beside)?.into_iter().enumerate() {
            let mut other = placed(definition, matrix, truth.vehicle + 1000 + n as u32, infinite_batteries);
            // The vehicles one spawn cut a document into share its group
            // (ropes between them are made, `physics::ropes`).
            other.group_id = truth.vehicle + 1000;
            armed(&mut other, truth);
            if !physics.add(&mut other) && n == 0 {
                return Err(format!("{}: our physics did not take {file}", truth.name));
            }
            vehicles.push(other);
        }
        for _ in 0..recorded_base.saturating_sub(other_base).min(1200) {
            clock += 1;
            let world_clock = clock_at(weather_anchor, other_base.saturating_add(clock));
            if let Some(world_clock) = world_clock {
                physics.board_mut().weather.tick(world_clock);
                physics.board_mut().clock = sensor_clock(world_clock);
            }
            physics.tick_logic(&mut vehicles, world_clock.map_or(clock, |clock| clock.elapsed));
            physics.step(&mut vehicles, clock);
        }
    }
    // The vehicles the document is cut into, as the original's spawn
    // makes them (`sw_core::cut`): the first is the one recorded, the
    // others go on beside it as in the original.
    let other_count = vehicles.len();
    if let Some(weather_clock) = clock_at(weather_anchor, recorded_base) {
        physics.board_mut().weather.tick(weather_clock);
        physics.board_mut().clock = sensor_clock(weather_clock);
    }
    for (n, definition) in vehicle_file(&truth.file, rom, beside)?.into_iter().enumerate() {
        // Diagnostics: `SW_ONLY_VEHICLES=0,2,3` places only those of the
        // vehicles the document is cut into (0 the first, the recorded
        // one; always placed); `SW_NO_ROPES=1` makes none of its ropes.
        if n > 0 && std::env::var("SW_ONLY_VEHICLES").is_ok_and(|v| !v.split(',').any(|k| k.trim() == n.to_string())) {
            continue;
        }
        let mut vehicle = placed(definition, &truth.spawn, truth.vehicle + n as u32, infinite_batteries);
        if std::env::var("SW_NO_ROPES").is_ok() {
            vehicle.definition.rope_links.clear();
        }
        vehicle.group_id = truth.vehicle;
        armed(&mut vehicle, truth);
        if !physics.add(&mut vehicle) && n == 0 {
            return Err(format!("{}: our physics did not take the vehicle", truth.name));
        }
        vehicles.insert(vehicles.len() - other_count, vehicle);
    }
    let main_count = vehicles.len() - other_count;
    let base = if compare_states { recorded_base } else { clock };
    let parts = vehicles[0].definition.moving_parts;
    let mut state_history = Vec::new();
    if compare_states {
        for vehicle in &mut vehicles[..main_count] {
            vehicle.write_state();
        }
        state_history.push(vehicles[..main_count].iter().map(|vehicle| vehicle.state.as_ref().map_or_else(Vec::new, |state| state.bytes().to_vec())).collect());
    }
    let ours_now = |vehicles: &[Vehicle], tick: u32| reference(&vehicles[0].motion(tick, parts)).expect("an event with a reference body");
    let mut our_elements = vec![elements_of(&sent(&vehicles[0], &physics, base))];
    let (dump_bodies, mut bodies_text) = (std::env::var("SW_DUMP_BODIES").is_ok(), String::new());

    // The original's first event is matched to ours by the start of the
    // motion: its tick T0 is our tick 1 + `shift`, `shift` being what puts
    // the two closest over the first two seconds.
    let first = truth.motion[0].0;
    // `SW_WAVE_CLOCK=recorded`: the sea at the original's network tick,
    // its wind settled first on ten seconds of the first waves told.
    let recorded_clock = waves && std::env::var("SW_WAVE_CLOCK").is_ok_and(|v| v == "recorded");
    WAVE_CLOCK.with(|c| c.set(if recorded_clock { i64::from(first) - 1 - i64::from(base) } else { 0 }));
    if recorded_clock {
        for t in i64::from(first).saturating_sub(600).max(1)..i64::from(first) {
            physics.sea_step(params(0), t as u32);
        }
    }
    let mut ours = vec![ours_now(&vehicles, base)];
    let mut seat: Option<u32> = None;
    let mut block = InputBlock::default();
    let mut notes = Vec::new();
    let mut tick = 0u32;
    #[allow(clippy::too_many_arguments)]
    fn step(vehicles: &mut [Vehicle], physics: &mut Physics, tick: u32, seat: Option<u32>, block: &InputBlock, waves: [f32; 3], weather_clock: Option<Clock>, body: Option<(&mut BodyWeather, u32)>) -> Vec<Event> {
        // The bodies' wind first, of the weather before its tick
        // (`sub_1403CBAE0` first in the world step).
        if let Some((body, recorded)) = body {
            physics.set_weather(Some(&body.weather));
            body.step_to(recorded);
        }
        if let Some(weather_clock) = weather_clock {
            physics.board_mut().weather.tick(weather_clock);
            physics.board_mut().clock = sensor_clock(weather_clock);
        }
        if let (Some(seat), Some(logic)) = (seat, vehicles[0].logic.as_mut()) {
            if let Some(input) = logic.seat_input(seat) {
                feed(block, false, input);
            }
        }
        physics.sea_step(waves, (i64::from(tick) + WAVE_CLOCK.with(|c| c.get())).max(0) as u32);
        // The wind the waves were told of is the weather's at sea level,
        // in hundreds of m/s (`weather_waves.md` 2.1, 3).
        let sign = WIND_SIGN.load(std::sync::atomic::Ordering::Relaxed) as f32;
        physics.set_wind([sign * waves[0] * 100.0, sign * waves[1] * 100.0]);
        recorded_wind_for_parts(physics, [sign * waves[0], sign * waves[1]]);
        // The original's component ticks use the world's elapsed clock.
        // The packet's network tick can be offset from it (two ticks in
        // these captures); the motion step still uses the packet tick.
        physics.tick_logic(vehicles, weather_clock.map_or(tick, |clock| clock.elapsed));
        physics.move_characters(vehicles);
        physics.step(vehicles, tick)
    }
    // `SW_MATCH_TICKS=n`: a recording told tick by tick needs no matching,
    // so its inputs can start sooner than after [`MATCH_TICKS`].
    let match_ticks = std::env::var("SW_MATCH_TICKS").ok().and_then(|v| v.parse::<u32>().ok()).unwrap_or(MATCH_TICKS);
    while tick < match_ticks {
        tick += 1;
        if let Some((_, rate)) = rates.iter().find(|(at, _)| *at == recorded_zero + tick) {
            physics.fix_rate(*rate);
        }
        step(&mut vehicles, &mut physics, base + tick, seat, &block, params(tick), clock_at(weather_anchor, base + tick), body_weather.as_mut().map(|b| (b, recorded_zero + tick)));
        if compare_states {
            for vehicle in &mut vehicles[..main_count] {
                vehicle.write_state();
            }
            state_history.push(vehicles[..main_count].iter().map(|vehicle| vehicle.state.as_ref().map_or_else(Vec::new, |state| state.bytes().to_vec())).collect());
        }
        ours.push(ours_now(&vehicles, base + tick));
        our_elements.push(elements_of(&sent(&vehicles[0], &physics, base + tick)));
        wheel_trace(&truth.name, tick, &vehicles[0], &physics, ours.last().unwrap(), our_elements.last().unwrap());
        if dump_bodies && tick % 5 == 0 {
            bodies_text += &told_bodies(&vehicles, tick);
            for rope in physics.ropes_told() {
                bodies_text += &format!("rope {tick} {rope}\n");
            }
        }
        group_trace(&truth.name, base + tick, &vehicles, &physics);
    }
    let (shift, matched) = {
        // The first half second when it is told densely enough: later a
        // tumbling craft's error says more about chance than about the shift.
        let within = |ticks: u32| -> Vec<&(u32, Pose)> { truth.motion.iter().filter(|(t, _)| *t - first <= ticks).collect() };
        let early = Some(within(30)).filter(|e| e.len() >= 10).unwrap_or_else(|| within(120));
        let error = |shift: i64| -> f64 {
            early.iter().map(|(t, p)| distance(p.at, ours[(i64::from(*t - first) + 1 + shift).clamp(0, match_ticks as i64) as usize].at)).sum::<f64>()
                / early.len() as f64
        };
        // From -2: the original may tell a vehicle's pose first as spawned,
        // before its first step.
        let shift = (-2..=20).min_by(|a, b| error(*a).total_cmp(&error(*b))).unwrap_or(0);
        if match_ticks < MATCH_TICKS {
            (0, error(0))
        } else {
            (shift, error(shift))
        }
    };
    let to_ours = |t: u32| i64::from(t) - i64::from(first) + 1 + shift;
    let last = truth.end_tick.max(truth.motion.last().unwrap().0);
    let state_end = truth.states.iter().map(|state| i64::from(state.tick) - i64::from(recorded_base)).max().unwrap_or(0);
    let end = to_ours(last).max(if compare_states { state_end } else { 0 }).max(match_ticks as i64 + 1) as u32;

    // The recording stamps an input with the scripted client's last update
    // before it sent it; the original acts on it [`INPUT_LAG`] ticks later.
    // `SW_INPUT_LAG=n` takes another number. What a script did it did in
    // that very tick.
    let input_lag = std::env::var("SW_INPUT_LAG").ok().and_then(|v| v.parse::<i64>().ok()).unwrap_or(INPUT_LAG);
    let mut inputs: Vec<(u32, &Input)> = truth.inputs.iter().map(|(t, i)| {
        let input_lag = if matches!(i, Input::Axes { .. }) { 0 } else { input_lag };
        let tick = input_lag + if compare_states { i64::from(*t) - i64::from(recorded_base) } else { to_ours(*t) };
        (tick.max(0) as u32, i)
    }).collect();
    inputs.sort_by_key(|(t, _)| *t);
    if inputs.iter().find(|(_, i)| !matches!(i, Input::Weather(_))).is_some_and(|(t, _)| *t <= match_ticks) {
        notes.push(format!("inputs from our tick {} given at {}", inputs[0].0, match_ticks + 1));
    }
    let mut next = 0;
    let with_character = std::env::var("SW_TRUTH_NO_CHARACTER").is_err();
    let mut seat_catalog = definitions(rom);
    while tick < end {
        tick += 1;
        while next < inputs.len() && inputs[next].0 <= tick {
            let logic = vehicles[0].logic.as_mut();
            match (inputs[next].1, logic) {
                (Input::Seat { body, voxel }, Some(logic)) => {
                    seat = logic.seat_at(*body, *voxel);
                    match seat {
                        Some(s) => {
                            logic.occupy(s, true);
                            // The scripted client's character sits there too
                            // (event 20 on the original's own copy,
                            // `sub_140449740`): its capsule rides the seat
                            // on a fixed constraint, 2.5 kg on the vehicle.
                            // `SW_TRUTH_NO_CHARACTER=1` leaves it out.
                            if with_character {
                                if let Some(at) = crate::physics::seat_at_of(&vehicles[0], *body, *voxel, &mut seat_catalog) {
                                    // It has been on dry land before, and
                                    // so is not afloat (`+608`).
                                    let [x, y, z] = vehicles[0].transform.pos;
                                    let live = crate::physics::CharacterLive {
                                        id: TRUTH_CHARACTER,
                                        position: [x, y.max(100.0), z],
                                        male: true,
                                        look: [0.0; 2],
                                        seated: false,
                                        dead: false,
                                        keys: Default::default(),
                                        outfit: 0,
                                        npc: false,
                                    };
                                    physics.keep_characters(&[live]);
                                    physics.move_characters(&vehicles);
                                    physics.seat_character(&vehicles, TRUTH_CHARACTER, &at);
                                }
                            }
                        }
                        None => notes.push(format!("no seat at body {body} {voxel:?}")),
                    }
                }
                (Input::Unseat, Some(logic)) => {
                    if let Some(s) = seat.take() {
                        logic.occupy(s, false);
                    }
                    // Got up and walked off: the character's bodies go.
                    physics.keep_characters(&[]);
                }
                (Input::Press { voxel, pressed }, Some(logic)) => {
                    if logic.press(*voxel, [0.0; 3], *pressed, false).is_none() {
                        notes.push(format!("nothing to press at {voxel:?}"));
                    }
                }
                (Input::Buttons { words, .. }, _) => block.buttons = *words,
                (Input::Axes { voxel, axes, keys }, _) => {
                    let input = vehicles[..main_count].iter_mut().find_map(|v| {
                        let bodies = v.definition.bodies.len() as u32;
                        let logic = v.logic.as_mut()?;
                        let seat = (0..bodies).find_map(|b| logic.seat_at(b, *voxel))?;
                        logic.seat_input(seat)
                    });
                    match input {
                        Some(input) => {
                            input.axis_input[..4].copy_from_slice(axes);
                            input.key_in = *keys;
                        }
                        None => notes.push(format!("no seat at {voxel:?}")),
                    }
                }
                // Where the character is and the weather are not ours to
                // simulate (the sea here is flat).
                (Input::Away(_) | Input::Weather(_), _) => {}
                (input, None) => notes.push(format!("{input:?}: the vehicle has no logic")),
            }
            next += 1;
        }
        if let Some((_, rate)) = rates.iter().find(|(at, _)| *at == recorded_zero + tick) {
            physics.fix_rate(*rate);
        }
        step(&mut vehicles, &mut physics, base + tick, seat, &block, params(tick), clock_at(weather_anchor, base + tick), body_weather.as_mut().map(|b| (b, recorded_zero + tick)));
        if compare_states {
            for vehicle in &mut vehicles[..main_count] {
                vehicle.write_state();
            }
            state_history.push(vehicles[..main_count].iter().map(|vehicle| vehicle.state.as_ref().map_or_else(Vec::new, |state| state.bytes().to_vec())).collect());
        }
        ours.push(ours_now(&vehicles, base + tick));
        our_elements.push(elements_of(&sent(&vehicles[0], &physics, base + tick)));
        wheel_trace(&truth.name, tick, &vehicles[0], &physics, ours.last().unwrap(), our_elements.last().unwrap());
        if dump_bodies && tick % 5 == 0 {
            bodies_text += &told_bodies(&vehicles, tick);
            for rope in physics.ropes_told() {
                bodies_text += &format!("rope {tick} {rope}\n");
            }
        }
        group_trace(&truth.name, base + tick, &vehicles, &physics);
    }
    let ticks = ours.len();
    // Diagnostics: `SW_DUMP_OURS=<folder>` writes our reference body's
    // track as the recording's `motion` lines (at the original's ticks),
    // one file per scenario and library; with `SW_DUMP_BODIES=1` also where
    // all bodies of all the scene's vehicles are, every 5 ticks as message
    // 18 tells it, and the ropes between them.
    if let Ok(folder) = std::env::var("SW_DUMP_OURS") {
        let mut text = format!("spawn_tick {}\n", truth.spawn_tick);
        for (t, p) in ours.iter().enumerate() {
            let at = i64::from(first) + t as i64 - 1 - shift;
            text += &format!("motion {at} {at} 1 1 {} {} {} {} {} {} {}\n", p.rot[0], p.rot[1], p.rot[2], p.rot[3], p.at[0], p.at[1], p.at[2]);
        }
        text += &bodies_text;
        let file = Path::new(&folder).join(format!("{}-{:?}.ours", truth.name, sw_core::space::backend::backend()));
        let _ = std::fs::write(file, text);
    }
    let ours = Track(ours);
    let events: Vec<(i64, Pose)> = truth.motion.iter().map(|(t, p)| (to_ours(*t), *p)).collect();
    let told: Vec<(i64, i64, Pose)> = events.iter().enumerate().map(|(n, (t, p))| (*t, truth.due_after(n), *p)).collect();
    let orig = Track::told(&told, ticks);
    let end = ticks as i64 - 1;

    let name = &format!("{}{}{}", truth.name, if waves { " on waves" } else { "" }, if skin { " with skin forces" } else { "" });
    let mut lines = vec![format!(
        "physics: groundtruth {name}: {} {}, {} event(s) over {:.1} s, their first at our tick {} (mean {:.3} m apart over the first 2 s){}",
        truth.kind,
        truth.file,
        truth.motion.len(),
        seconds(i64::from(last - first)),
        1 + shift,
        matched,
        if notes.is_empty() { String::new() } else { format!("; {}", notes.join("; ")) }
    )];
    lines.push(format!("physics: groundtruth {name} start: original {}, ours {}", place(orig.at(1 + shift).at), place(ours.at(1 + shift).at)));
    // What floats it: each piece's weight, what displaces water and what
    // its tanks hold.
    let definition = &vehicles[0].definition;
    let hulls: Vec<&sw_core::hull::Hull> = match &definition.assembly {
        Some(assembly) => assembly.pieces.iter().map(|p| &p.hull).collect(),
        None => definition.hull.iter().map(|h| &**h).collect(),
    };
    let pieces: Vec<String> = hulls
        .iter()
        .map(|h| {
            let lifted = h.cells.iter().zip(&h.shares).fold([0.0; 3], |sum, (c, s)| [0, 1, 2].map(|i| sum[i] + f64::from(c[i] * s)));
            let amount: f64 = h.shares.iter().map(|s| f64::from(*s)).sum();
            let carried: f64 = h.carried.iter().map(|(_, n)| f64::from(*n)).sum();
            let tanks_y = h.carried.iter().map(|(at, n)| f64::from(at[1] * n)).sum::<f64>() / carried.max(1e-9);
            format!(
                "{:.1} kg at y {:.2}, {:.3} m3 ({} cell(s), {} solid, {}) at y {:.2}, tanks {carried:.0} N at y {tanks_y:.2}",
                h.mass,
                h.centre[1],
                h.volume(),
                h.cells.len(),
                h.solid,
                if h.generated { "generator" } else { "fallback" },
                lifted[1] / amount.max(1e-9)
            )
        })
        .collect();
    lines.push(format!("physics: groundtruth {name} pieces: {}", pieces.join("; ")));
    // The volume as the flood from outside had it, before the generator.
    if let Ok(weighed) = weighed_file(&truth.file, rom, beside) {
        let flooded: Vec<sw_core::mass::BodyMass> = weighed.iter().cloned().map(|b| sw_core::mass::BodyMass { displaced: None, ..b }).collect();
        let volume = |bodies: &[sw_core::mass::BodyMass]| sw_core::hull::Hull::of(bodies).map_or(0.0, |h| h.volume());
        lines.push(format!("physics: groundtruth {name} displaces {:.3} m3, by the flood {:.3} m3", volume(&weighed), volume(&flooded)));
    }
    if truth.kind == "drop" || truth.kind == "float" {
        let fall: Vec<String> = [0.0, 0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 3.0, 5.0, 7.0, 10.0]
            .iter()
            .map(|s| {
                let t = 1 + shift + (s * TICKS) as i64;
                format!("{s}s {:.2}/{:.2}", orig.at(t).at[1], ours.at(t).at[1])
            })
            .collect();
        lines.push(format!("physics: groundtruth {name} height y original/ours: {}", fall.join(", ")));
        // What it is: mass, cells, skin.
        if let Some(hull) = vehicles.first().and_then(|v| v.definition.hull.clone()) {
            lines.push(format!("physics: groundtruth {name} body: {:.0} kg, {} cell(s) ({:.2} m3, floats {:.0} kg at k), skin {} face(s) {:.1} m2, pieces {}", hull.mass, hull.cells.len(), hull.volume(), hull.volume() * sw_core::space::water_density(hull.mass), hull.skin.faces, hull.skin.area, vehicles[0].definition.assembly.as_ref().map_or(1, |a| a.pieces.len())));
        }
        // How it lies while it goes down: pitch and roll.
        let lies: Vec<String> = [1.0, 2.0, 3.0, 5.0, 10.0]
            .iter()
            .map(|s| {
                let t = 1 + shift + (s * TICKS) as i64;
                let ((op, or), (up, ur)) = (attitude(orig.at(t).rot), attitude(ours.at(t).rot));
                format!("{s}s {op:.0}/{up:.0} {or:.0}/{ur:.0}")
            })
            .collect();
        lines.push(format!("physics: groundtruth {name} pitch, roll deg original/ours: {}", lies.join(", ")));
        // The fastest it went down over a second, and where it ended up.
        let sink = |track: &Track| (1..end - 60).map(|t| track.at(t).at[1] - track.at(t + 60).at[1]).fold(0.0f64, f64::max);
        lines.push(format!("physics: groundtruth {name} fastest down over a second original/ours: {:.2}/{:.2} m/s; lowest y {:.2}/{:.2}", sink(&orig), sink(&ours), (0..=end).map(|t| orig.at(t).at[1]).fold(f64::MAX, f64::min), (0..=end).map(|t| ours.at(t).at[1]).fold(f64::MAX, f64::min)));
        let later: Vec<String> = [1.0, 2.0, 3.0, 5.0, 10.0, 20.0]
            .iter()
            .map(|s| {
                let t = 1 + shift + (s * TICKS) as i64;
                let ((op, or), (up, ur)) = (attitude(orig.at(t).rot), attitude(ours.at(t).rot));
                format!("{s}s y {:.2}/{:.2} pitch {op:.0}/{up:.0} roll {or:.0}/{ur:.0}", orig.at(t).at[1], ours.at(t).at[1])
            })
            .collect();
        lines.push(format!("physics: groundtruth {name} later original/ours: {}", later.join(", ")));
        // The first landing: the lowest point of the fall (the first tick
        // it stops going down, within 5 s), and how high it comes up again
        // in the 3 s after.
        let bounce = |track: &Track| {
            let start = 1 + shift;
            let landed = (start + 1..start + 300).find(|t| track.at(*t + 5).at[1] >= track.at(*t).at[1] - 1e-4).unwrap_or(start);
            let low = track.at(landed).at[1];
            let high = (landed..landed + 180).map(|t| track.at(t).at[1]).fold(low, f64::max);
            (seconds(landed - start), low, high - low)
        };
        let ((ot, ol, ob), (ut, ul, ub)) = (bounce(&orig), bounce(&ours));
        lines.push(format!("physics: groundtruth {name} lands at {ot:.2}/{ut:.2} s at y {ol:.2}/{ul:.2}, bounces {ob:.2}/{ub:.2} m"));
    }
    // At rest before anybody did anything.
    let first_input = inputs.iter().find(|(_, i)| !matches!(i, Input::Weather(_))).map_or(end, |(t, _)| i64::from(*t) - 1).min(end);
    let (o, u) = (orig.at(first_input), ours.at(first_input));
    let ((op, or), (up, ur)) = (attitude(o.rot), attitude(u.rot));
    lines.push(format!(
        "physics: groundtruth {name} rest at {:.1} s: centre y {:.3}/{:.3} ({:+.3}), pitch {op:.2}/{up:.2}, roll {or:.2}/{ur:.2} deg, settled after {:.1}/{:.1} s, {:.2} m apart",
        seconds(first_input),
        o.at[1],
        u.at[1],
        u.at[1] - o.at[1],
        seconds(orig.settled(first_input)),
        seconds(ours.settled(first_input)),
        distance(o.at, u.at)
    ));
    // The same as a mean over the last ten seconds before it: the
    // original's sea is never flat, and a floating vehicle never still.
    let from = (first_input - 10 * TICKS as i64).max(1 + shift);
    if first_input - from >= TICKS as i64 {
        let mean = |track: &Track| {
            let n = (first_input - from + 1) as f64;
            let (mut y, mut pitch, mut roll) = (0.0, 0.0, 0.0);
            for t in from..=first_input {
                let pose = track.at(t);
                let (p, r) = attitude(pose.rot);
                (y, pitch, roll) = (y + pose.at[1] / n, pitch + p / n, roll + r / n);
            }
            (y, pitch, roll)
        };
        let ((oy, op, or), (uy, up, ur)) = (mean(&orig), mean(&ours));
        lines.push(format!(
            "physics: groundtruth {name} mean over {:.1}-{:.1} s: centre y {oy:.3}/{uy:.3} ({:+.3}), pitch {op:.2}/{up:.2}, roll {or:.2}/{ur:.2} deg",
            seconds(from),
            seconds(first_input),
            uy - oy
        ));
    }
    // How it moves at rest: the spread of height, pitch and roll over the
    // ten seconds before the first input.
    let spread = |track: &Track| {
        let (mut y, mut p, mut r) = ((f64::MAX, f64::MIN), (f64::MAX, f64::MIN), (f64::MAX, f64::MIN));
        for t in (first_input - 600).max(0)..=first_input {
            let pose = track.at(t);
            let (pitch, roll) = attitude(pose.rot);
            y = (y.0.min(pose.at[1]), y.1.max(pose.at[1]));
            p = (p.0.min(pitch), p.1.max(pitch));
            r = (r.0.min(roll), r.1.max(roll));
        }
        format!("y {:.3}..{:.3}, pitch {:.2}..{:.2}, roll {:.2}..{:.2}", y.0, y.1, p.0, p.1, r.0, r.1)
    };
    lines.push(format!("physics: groundtruth {name} the 10 s before the first input: original {}; ours {}", spread(&orig), spread(&ours)));
    // Where a driven or flown vehicle is every 4 s, its height and
    // attitude.
    if truth.kind == "drive" || truth.kind == "fly" {
        let path: Vec<String> = (1..=(end / 240))
            .map(|k| {
                let t = k * 240;
                let ((op, or), (up, ur)) = (attitude(orig.at(t).rot), attitude(ours.at(t).rot));
                format!("{:.0}s y {:.1}/{:.1} p {op:.0}/{up:.0} r {or:.0}/{ur:.0}", seconds(t), orig.at(t).at[1], ours.at(t).at[1])
            })
            .collect();
        lines.push(format!("physics: groundtruth {name} every 4 s original/ours: {}", path.join(", ")));
    }
    // Speeds after the first key held.
    let keys_from = inputs.iter().find(|(_, i)| matches!(i, Input::Buttons { words, .. } if words[0] != 0)).map(|(t, _)| i64::from(*t));
    if let Some(from) = keys_from {
        let speeds: Vec<String> = [5.0, 10.0, 20.0]
            .iter()
            .filter(|s| from + (**s * TICKS) as i64 <= end)
            .map(|s| {
                let t = from + (s * TICKS) as i64;
                format!("{s}s {:.2}/{:.2}", orig.speed(t), ours.speed(t))
            })
            .collect();
        lines.push(format!("physics: groundtruth {name} speed m/s original/ours after the first keys: {}", speeds.join(", ")));
    }
    // Each stretch of keys held.
    let held: Vec<(i64, i64, &str)> = inputs
        .iter()
        .enumerate()
        .filter_map(|(n, (t, i))| match i {
            Input::Buttons { words, keys } if words[0] != 0 => {
                let until = inputs[n + 1..].iter().find(|(_, i)| matches!(i, Input::Buttons { .. } | Input::Unseat)).map_or(end, |(t, _)| i64::from(*t));
                Some((i64::from(*t), until.min(end), keys.as_str()))
            }
            _ => None,
        })
        .collect();
    for (from, to, keys) in held {
        if to - from < 60 {
            continue;
        }
        let half = (from + to) / 2;
        let rate = |track: &Track| track.turned(half, to) / seconds(to - half);
        let climbs = keys.chars().any(|c| "UN".contains(c));
        let mut what = format!(
            "physics: groundtruth {name} {keys} {:.1}-{:.1} s: speed at its end {:.2}/{:.2} m/s, turn {:.2}/{:.2} deg/s",
            seconds(from),
            seconds(to),
            orig.speed(to - 30),
            ours.speed(to - 30),
            rate(&orig),
            rate(&ours)
        );
        if climbs {
            what += &format!(
                ", climb at most {:.2}/{:.2} m/s, rose {:.2}/{:.2} m",
                orig.climb(from, to),
                ours.climb(from, to),
                orig.at(to).at[1] - orig.at(from).at[1],
                ours.at(to).at[1] - ours.at(from).at[1]
            );
        }
        lines.push(what);
    }
    // The largest differences, at the original's events.
    let mut worst = (0.0f64, 0i64);
    let mut turned = (0.0f64, 0i64);
    for (t, p) in events.iter().filter(|(t, _)| (0..=end).contains(t)) {
        let u = ours.at(*t);
        let d = distance(p.at, u.at);
        if d > worst.0 {
            worst = (d, *t);
        }
        let a = angle(p.rot, u.rot);
        if a > turned.0 {
            turned = (a, *t);
        }
    }
    lines.push(format!(
        "physics: groundtruth {name} largest apart: {:.2} m at {:.1} s (original {}, ours {}), {:.1} deg at {:.1} s; at the end {:.2} m, {:.1} deg",
        worst.0,
        seconds(worst.1),
        place(orig.at(worst.1).at),
        place(ours.at(worst.1).at),
        turned.0,
        seconds(turned.1),
        distance(orig.at(end).at, ours.at(end).at),
        angle(orig.at(end).rot, ours.at(end).rot)
    ));
    let theirs: Vec<(i64, &Vec<Element>)> = truth.elements.iter().map(|(t, e)| (to_ours(*t), e)).collect();
    let mine: Vec<(i64, &Vec<Element>)> = our_elements.iter().enumerate().map(|(t, e)| (t as i64, e)).collect();
    let named = element_names(&truth.file, rom, beside).unwrap_or_default();
    // Our joints at the end: where each stands and what its motor was told.
    if let Some(drive) = vehicles[0].logic.as_ref().map(|l| l.drive()).filter(|d| !d.joints.is_empty()) {
        let said: Vec<String> = drive
            .joints
            .iter()
            .take(8)
            .map(|j| format!("{:?} at {:.2} in {:.2} told {:.2} with {:.0}{}", j.params.mode, j.state.reading, j.state.axis_value, j.state.command.target, j.state.command.strength, if j.state.command.on { "" } else { " (off)" }))
            .collect();
        lines.push(format!("physics: groundtruth {name} joints at the end: {}", said.join("; ")));
    }
    // The vehicle against the original's, element by element: both are
    // the first vehicle the document is cut into.
    let theirs_count = theirs.iter().map(|(_, e)| e.len()).max().unwrap_or(0);
    let ours_count = mine.iter().map(|(_, e)| e.len()).max().unwrap_or(0);
    if theirs_count != ours_count {
        lines.push(format!("physics: groundtruth {name}: the original's events 129 have {theirs_count} element(s), ours {ours_count}"));
    }
    lines.extend(bodies_apart(name, &theirs, &mine, first_input, end, truth.other_motion, &named));
    let pressed_from = inputs.iter().find(|(_, i)| matches!(i, Input::Press { pressed: true, .. })).map(|(t, _)| i64::from(*t));
    if truth.kind == "fire" {
        let from = pressed_from.unwrap_or(1 + shift);
        lines.push(format!(
            "physics: groundtruth {name} from the first press at {:.1} s: top speed {:.2}/{:.2} m/s, top climb {:.2}/{:.2} m/s, largest acceleration {:.1}/{:.1} m/s2, rose {:.1}/{:.1} m",
            seconds(from),
            orig.top_speed(from, end),
            ours.top_speed(from, end),
            orig.climb(from, end),
            ours.climb(from, end),
            orig.top_acceleration(from, end),
            ours.top_acceleration(from, end),
            orig.at(end).at[1] - orig.at(from).at[1],
            ours.at(end).at[1] - ours.at(from).at[1]
        ));
    }
    if truth.kind == "air" {
        lines.extend(airborne(name, &orig, &ours, 1 + shift, end));
    }
    let said: Vec<(i64, &Said)> = truth.said.iter().map(|(t, s)| (to_ours(*t), s)).collect();
    lines.extend(damage(name, &said, &orig, &ours, end));
    if truth.kind == "float" || said.iter().any(|(_, s)| matches!(s, Said::Waves(_))) {
        lines.extend(heave(name, &said, &truth.inputs, &orig, &ours, 180.min(end - 1), end));
    }
    if compare_states {
        if vehicles[0].definition.state.is_some() {
            lines.extend(state_field_report(
                &truth.name,
                &from_changes(truth, state_history.first().cloned().unwrap_or_default()),
                &state_history,
                // `SW_STATE_LAG=n` compares each block with ours n ticks
                // earlier (diagnostics of the alignment).
                |tick| i64::from(tick) - i64::from(recorded_base) - std::env::var("SW_STATE_LAG").ok().and_then(|v| v.parse::<i64>().ok()).unwrap_or(0),
                &vehicles[..main_count],
            ));
        } else {
            lines.push(format!("state diff {}: Rust could not make a certain layout", truth.name));
        }
    }
    let aways: Vec<(i64, f64)> = inputs.iter().filter_map(|(t, i)| if let Input::Away(d) = i { Some((i64::from(*t), *d)) } else { None }).collect();
    if !aways.is_empty() || said.iter().any(|(_, s)| matches!(s, Said::State(_))) {
        lines.extend(cadence(name, &events, &said, &aways, end));
    }
    Ok(Compared { lines })
}

/// How an aircraft that flies by itself went: when and how fast it left the
/// ground, its height and speed every 2 s, its climb, and how fast it
/// rolled, pitched and turned (a plane that rolls over shows here).
fn airborne(name: &str, orig: &Track, ours: &Track, start: i64, end: i64) -> Vec<String> {
    let ground = |track: &Track| track.at(start + 60).at[1];
    let (og, ug) = (ground(orig), ground(ours));
    let speed3 = |track: &Track, t: i64| track.velocity(t).iter().map(|v| v * v).sum::<f64>().sqrt();
    let lifted = |track: &Track, g: f64| {
        (start + 60..=end).find(|t| track.at(*t).at[1] - g > 2.0).map_or("never".to_owned(), |t| format!("at {:.1} s going {:.1} m/s", seconds(t - start), speed3(track, t)))
    };
    let mut out = vec![format!(
        "physics: groundtruth {name} left the ground (2 m up) original {}, ours {}; climb at most {:.2}/{:.2} m/s",
        lifted(orig, og),
        lifted(ours, ug),
        orig.climb(start, end),
        ours.climb(start, end)
    )];
    let samples: Vec<String> = (1..)
        .map(|k| start + 120 * k)
        .take_while(|t| *t <= end)
        .map(|t| format!("{:.0}s {:.1}/{:.1}m {:.1}/{:.1}m/s", seconds(t - start), orig.at(t).at[1] - og, ours.at(t).at[1] - ug, speed3(orig, t), speed3(ours, t)))
        .collect();
    for chunk in samples.chunks(6) {
        out.push(format!("physics: groundtruth {name} height/speed original/ours: {}", chunk.join(", ")));
    }
    // Rates over a quarter second, degrees a second: the largest and the
    // mean of the last five seconds.
    let rates = |track: &Track| -> ([f64; 3], [f64; 3]) {
        let rate = |t: i64| -> [f64; 3] {
            let (a, b) = (track.at(t - 8).rot, track.at(t + 7).rot);
            let ((ap, ar), (bp, br)) = (attitude(a), attitude(b));
            let dh = (heading(b) - heading(a) + 540.0).rem_euclid(360.0) - 180.0;
            [(br - ar) * TICKS / 15.0, (bp - ap) * TICKS / 15.0, dh * TICKS / 15.0]
        };
        let mut top = [0.0f64; 3];
        let mut late = [0.0f64; 3];
        let from = (end - 300).max(start);
        for t in start + 8..=end - 8 {
            let r = rate(t);
            for i in 0..3 {
                top[i] = top[i].max(r[i].abs());
                if t >= from {
                    late[i] += r[i] / (end - 8 - from + 1).max(1) as f64;
                }
            }
        }
        (top, late)
    };
    // The first six seconds closely: height, speed, pitch and roll.
    let early: Vec<String> = (1..=24)
        .map(|k| start + 15 * k)
        .filter(|t| *t <= end)
        .map(|t| {
            let ((op, or), (up, ur)) = (attitude(orig.at(t).rot), attitude(ours.at(t).rot));
            format!("{:.2}s {:.1}/{:.1}m {:.1}/{:.1}m/s p{op:.0}/{up:.0} r{or:.0}/{ur:.0}", seconds(t - start), orig.at(t).at[1] - og, ours.at(t).at[1] - ug, speed3(orig, t), speed3(ours, t))
        })
        .collect();
    for chunk in early.chunks(6) {
        out.push(format!("physics: groundtruth {name} early original/ours: {}", chunk.join(", ")));
    }
    // A craft that spins fast is seen only between events close together:
    // the original's come every 5 ticks (good to 2160 deg/s), ours every
    // tick.
    let spin = |track: &Track, t: i64, over: i64| ((heading(track.at(t + over).rot) - heading(track.at(t).rot) + 540.0).rem_euclid(360.0) - 180.0) * TICKS / over as f64;
    let spins: Vec<String> = (1..)
        .map(|k| start + 60 * k)
        .take_while(|t| *t + 5 <= end)
        .filter(|t| (*t - start) % 120 == 0)
        .map(|t| format!("{:.0}s {:.0}/{:.0}", seconds(t - start), spin(orig, t, 5), spin(ours, t, 1)))
        .collect();
    for chunk in spins.chunks(8) {
        out.push(format!("physics: groundtruth {name} yaw rate deg/s original/ours: {}", chunk.join(", ")));
    }
    let ((ot, ol), (ut, ul)) = (rates(orig), rates(ours));
    out.push(format!(
        "physics: groundtruth {name} roll/pitch/yaw rates deg/s, largest original {:.0}/{:.0}/{:.0} ours {:.0}/{:.0}/{:.0}; last 5 s original {:.1}/{:.1}/{:.1} ours {:.1}/{:.1}/{:.1}",
        ot[0], ot[1], ot[2], ut[0], ut[1], ut[2], ol[0], ol[1], ol[2], ul[0], ul[1], ul[2]
    ));
    out
}

/// The elements of a vehicle's events held from event to event, at tick
/// `at`, each as it is from the first element (the first body): the
/// reference body (kind 1) is told by its place in the world and the
/// others from it, and the original and we may have different reference
/// bodies.
fn held_at(events: &[(i64, &Vec<Element>)], at: i64) -> Vec<Option<Pose>> {
    let raw = held_raw(events, at);
    let kinds = held_kinds(events, at);
    let Some(reference) = kinds.iter().position(|k| *k == 1) else { return raw };
    let Some(r) = raw[reference] else { return raw };
    let mul = |a: [f32; 4], b: [f32; 4]| -> [f32; 4] {
        let ([ax, ay, az, aw], [bx, by, bz, bw]) = (a, b);
        [aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz]
    };
    let world: Vec<Option<Pose>> = raw
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let p = (*p)?;
            if i == reference {
                return Some(p);
            }
            let off = crate::vehicle::rotate(r.rot, p.at);
            Some(Pose { at: [0, 1, 2].map(|k| r.at[k] + off[k]), rot: mul(r.rot, p.rot) })
        })
        .collect();
    let Some(Some(first)) = world.first().copied() else { return world };
    let back = [-first.rot[0], -first.rot[1], -first.rot[2], first.rot[3]];
    world
        .iter()
        .map(|p| {
            p.map(|p| {
                let local = crate::vehicle::rotate(back, [0, 1, 2].map(|k| p.at[k] - first.at[k]));
                Pose { at: local, rot: mul(back, p.rot) }
            })
        })
        .collect()
}

/// The kind each element had in the last event that told it.
fn held_kinds(events: &[(i64, &Vec<Element>)], at: i64) -> Vec<u8> {
    let mut out: Vec<u8> = Vec::new();
    for (tick, elements) in events {
        if *tick > at {
            break;
        }
        if out.len() < elements.len() {
            out.resize(elements.len(), 0);
        }
        for (i, (kind, _)) in elements.iter().enumerate() {
            if *kind != 0 {
                out[i] = *kind;
            }
        }
    }
    out
}

/// Each element's last pose as told, at tick `at`.
fn held_raw(events: &[(i64, &Vec<Element>)], at: i64) -> Vec<Option<Pose>> {
    let mut out: Vec<Option<Pose>> = Vec::new();
    for (tick, elements) in events {
        if *tick > at {
            break;
        }
        if out.len() < elements.len() {
            out.resize(elements.len(), None);
        }
        for (i, (kind, pose)) in elements.iter().enumerate() {
            if *kind != 0 {
                out[i] = *pose;
            }
        }
    }
    out
}

/// The bodies (and moving parts) of a vehicle against each other: every
/// element after the first is relative to the reference body. At rest and
/// at the end, how far the original's and ours are apart.
/// What each element of event 129 of a vehicle file is: a body, by the
/// joints that hold it (the "a" halves' definitions, shortened), or one of
/// the ray-cast wheels that follow the bodies.
/// Those of the first vehicle the file is cut into.
fn element_names(file: &str, rom: &Path, beside: &Path) -> Result<Vec<String>, String> {
    let text = first_text(file, rom, beside)?;
    let mut catalog = definitions(rom);
    let plan = sw_core::blueprint::Blueprint::parse(&text)?;
    let pairs = sw_core::joint::pairs(&plan, &mut catalog);
    let mut names: Vec<String> = (0..plan.bodies.len())
        .map(|b| {
            let mut held: Vec<String> = pairs
                .iter()
                .filter(|p| (p.a.0 == b || p.b.0 == b) && p.a.0 != p.b.0)
                .map(|p| plan.bodies[p.a.0].components[p.a.1].definition.replace("multibody_", "").to_string())
                .collect();
            held.sort();
            held.dedup();
            if held.is_empty() { format!("body {b} (no joint)") } else { format!("body {b} ({})", held.join(" ")) }
        })
        .collect();
    let wheels = plan.bodies.iter().flat_map(|b| &b.components).filter(|c| catalog.get(&c.definition).is_ok_and(|k| k.class == crate::vehicle::MOVING_PART_CLASS));
    names.extend(wheels.map(|c| format!("wheel {}", c.definition)));
    Ok(names)
}

fn bodies_apart(
    name: &str,
    theirs: &[(i64, &Vec<Element>)],
    mine: &[(i64, &Vec<Element>)],
    rest: i64,
    end: i64,
    other_motion: usize,
    named: &[String],
) -> Vec<String> {
    let count = theirs.iter().map(|(_, e)| e.len()).max().unwrap_or(0);
    if count < 2 {
        return Vec::new();
    }
    let ours_count = mine.iter().map(|(_, e)| e.len()).max().unwrap_or(0);
    let apart = |at: i64| -> (f64, f64, usize) {
        let (a, b) = (held_at(theirs, at), held_at(mine, at));
        let mut worst = (0.0f64, 0.0f64, 0usize);
        for i in 1..a.len().min(b.len()) {
            if let (Some(p), Some(q)) = (a[i], b[i]) {
                let (d, r) = (distance(p.at, q.at), angle(p.rot, q.rot));
                if d > worst.0 || r > worst.1 {
                    worst = (worst.0.max(d), worst.1.max(r), i);
                }
            }
        }
        worst
    };
    let (rd, ra, ri) = apart(rest);
    let (ed, ea, ei) = apart(end);
    // The three elements furthest apart at rest and at the end, and what
    // they are.
    let ranked = |at: i64| -> Vec<String> {
        let (a, b) = (held_at(theirs, at), held_at(mine, at));
        let mut all: Vec<(f64, f64, usize)> = (1..a.len().min(b.len()))
            .filter_map(|i| match (a[i], b[i]) {
                (Some(p), Some(q)) => Some((distance(p.at, q.at), angle(p.rot, q.rot), i)),
                _ => None,
            })
            .collect();
        all.sort_by(|x, y| (y.0 + y.1 / 57.3).total_cmp(&(x.0 + x.1 / 57.3)));
        all.iter().take(3).map(|(d, r, i)| format!("{i} {} {d:.2} m {r:.0} deg", named.get(*i).map_or("?", |s| s.as_str()))).collect()
    };
    let detail = format!("physics: groundtruth {name} bodies worst at rest: {}; at the end: {}", ranked(rest).join(", "), ranked(end).join(", "));
    // The worst one's poses at rest, the original's and ours.
    let poses = {
        let (a, b) = (held_at(theirs, rest), held_at(mine, rest));
        let worst = (1..a.len().min(b.len())).max_by(|x, y| {
            let f = |i: usize| match (a[i], b[i]) {
                (Some(p), Some(q)) => distance(p.at, q.at) + angle(p.rot, q.rot) / 57.3,
                _ => 0.0,
            };
            f(*x).total_cmp(&f(*y))
        });
        worst.and_then(|i| a[i].zip(b[i]).map(|(p, q)| format!(" (element {i}: original at {:.2?} turned {:.3?}, ours at {:.2?} turned {:.3?})", p.at, p.rot, q.at, q.rot))).unwrap_or_default()
    };
    let poses = format!("physics: groundtruth {name} bodies worst pose{poses}");
    // Each element's turn apart, on the mean over the run, and the worst
    // three of those: how well the wheels' turn is followed.
    let mean_apart = {
        let mut sums: Vec<(f64, f64, usize)> = Vec::new();
        for at in (rest..end).step_by(6) {
            let (a, b) = (held_at(theirs, at), held_at(mine, at));
            let n = a.len().min(b.len());
            if sums.len() < n {
                sums.resize(n, (0.0, 0.0, 0));
            }
            for i in 1..n {
                if let (Some(p), Some(q)) = (a[i], b[i]) {
                    sums[i].0 += angle(p.rot, q.rot);
                    sums[i].1 += distance(p.at, q.at);
                    sums[i].2 += 1;
                }
            }
        }
        let mut each: Vec<(f64, f64, usize)> = sums.iter().enumerate().filter(|(_, s)| s.2 > 0).map(|(i, s)| (s.0 / s.2 as f64, s.1 / s.2 as f64, i)).collect();
        let all = if each.is_empty() { 0.0 } else { each.iter().map(|e| e.0).sum::<f64>() / each.len() as f64 };
        each.sort_by(|x, y| y.0.total_cmp(&x.0));
        let worst: Vec<String> = each.iter().take(3).map(|(r, d, i)| format!("{i} {} {r:.0} deg {d:.2} m", named.get(*i).map_or("?", |s| s.as_str()))).collect();
        format!("physics: groundtruth {name} bodies on the mean over the run: {all:.1} deg apart; worst {}", worst.join(", "))
    };
    vec![detail, poses, mean_apart, format!(
        "physics: groundtruth {name} bodies: {count}/{ours_count} element(s); relative poses apart at most {rd:.3} m, {ra:.1} deg at rest (element {ri}), {ed:.3} m, {ea:.1} deg at the end (element {ei}){}",
        if other_motion > 0 { format!("; the other vehicle: {other_motion} event(s)") } else { String::new() }
    )]
}

/// What the original said of damage (events 53 and 52), and the hardest
/// knock of each.
fn damage(name: &str, said: &[(i64, &Said)], orig: &Track, ours: &Track, end: i64) -> Vec<String> {
    let hits: Vec<(i64, bool, bool, u32, f64, f64)> = said
        .iter()
        .filter_map(|(t, s)| match s {
            Said::Damage { contact, other, body, amount, radius } => Some((*t, *contact, *other, *body, *amount, *radius)),
            _ => None,
        })
        .collect();
    if hits.is_empty() {
        return Vec::new();
    }
    let sum = |contact: bool, other: bool| -> (usize, f64, f64) {
        let mine: Vec<_> = hits.iter().filter(|h| h.1 == contact && h.2 == other).collect();
        (mine.len(), mine.iter().map(|h| h.4).sum(), mine.iter().map(|h| h.4).fold(0.0, f64::max))
    };
    let (dn, ds, dm) = sum(false, false);
    let (cn, cs, cm) = sum(true, false);
    let (on, os, _) = sum(false, true);
    vec![format!(
        "physics: groundtruth {name} damage (original only; ours has none): {dn} damage event(s) sum {ds:.1} max {dm:.1}, {cn} contact(s) sum {cs:.1} max {cm:.1}, the other vehicle {on} sum {os:.1}; first at {:.1} s; hardest knock {:.0}/{:.0} m/s2",
        seconds(hits[0].0),
        orig.top_acceleration(0, end),
        ours.top_acceleration(0, end)
    )]
}

/// How a floating vehicle moves on the waves: the spread of its height and
/// of its roll and pitch, from `from` to the end; and the waves the
/// original said it had.
fn heave(name: &str, said: &[(i64, &Said)], inputs: &[(u32, Input)], orig: &Track, ours: &Track, from: i64, end: i64) -> Vec<String> {
    if end <= from {
        return Vec::new();
    }
    let stats = |track: &Track| -> (f64, f64, f64, f64) {
        let n = (end - from + 1) as f64;
        let ys: Vec<f64> = (from..=end).map(|t| track.at(t).at[1]).collect();
        let rolls: Vec<f64> = (from..=end).map(|t| attitude(track.at(t).rot).1).collect();
        let pitches: Vec<f64> = (from..=end).map(|t| attitude(track.at(t).rot).0).collect();
        let spread = |v: &[f64]| {
            let mean = v.iter().sum::<f64>() / n;
            (v.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / n).sqrt()
        };
        (spread(&ys), spread(&rolls), rolls.iter().fold(0.0f64, |m, r| m.max(r.abs())), spread(&pitches))
    };
    let ((oy, or, om, op), (uy, ur, um, up)) = (stats(orig), stats(ours));
    // How far it went across the water over the time, metres.
    let drift = |track: &Track| {
        let (a, b) = (track.at(from).at, track.at(end).at);
        format!("{:.2} ({:+.1}, {:+.1})", ((b[0] - a[0]).powi(2) + (b[2] - a[2]).powi(2)).sqrt(), b[0] - a[0], b[2] - a[2])
    };
    let waves: Vec<[f64; 3]> = said.iter().filter_map(|(_, s)| if let Said::Waves(w) = s { Some(*w) } else { None }).collect();
    let weather = inputs.iter().find_map(|(_, i)| if let Input::Weather(w) = i { Some(*w) } else { None });
    let mut line = format!(
        "physics: groundtruth {name} on the water {:.1}-{:.1} s: heave {oy:.3}/{uy:.3} m, roll {or:.2}/{ur:.2} deg (at most {om:.1}/{um:.1}), pitch {op:.2}/{up:.2} deg, drift {}/{} m",
        seconds(from),
        seconds(end),
        drift(orig),
        drift(ours)
    );
    if let Some(w) = weather {
        line += &format!("; weather set to rain {}, fog {}, wind {}", w[0], w[1], w[2]);
    }
    if !waves.is_empty() {
        let amplitude = waves.iter().map(|w| w[2]).sum::<f64>() / waves.len() as f64;
        let top = waves.iter().map(|w| w[2]).fold(0.0, f64::max);
        let last = waves[waves.len() - 1];
        line += &format!("; {} wave event(s), amplitude mean {amplitude:.2} max {top:.2}, last wind ({:.1}, {:.1})", waves.len(), last[0], last[1]);
    }
    vec![line]
}

/// How often the original told of the vehicle (event 129) and of its state
/// (event 46), with the character at each distance it was moved to.
fn cadence(name: &str, events: &[(i64, Pose)], said: &[(i64, &Said)], aways: &[(i64, f64)], end: i64) -> Vec<String> {
    let mut bounds: Vec<(i64, f64)> = vec![(0, 0.0)];
    bounds.extend_from_slice(aways);
    let mut out = Vec::new();
    for (n, (from, distance)) in bounds.iter().enumerate() {
        let to = bounds.get(n + 1).map_or(end, |b| b.0);
        if to <= *from {
            continue;
        }
        let interval = |ticks: &[i64]| -> String {
            if ticks.len() < 2 {
                return "-".to_owned();
            }
            format!("{:.1}", (ticks[ticks.len() - 1] - ticks[0]) as f64 / (ticks.len() - 1) as f64)
        };
        let motion: Vec<i64> = events.iter().map(|(t, _)| *t).filter(|t| (*from..to).contains(t)).collect();
        let states: Vec<i64> = said.iter().filter(|(t, s)| matches!(s, Said::State(_)) && (*from..to).contains(t)).map(|(t, _)| *t).collect();
        let bytes: u64 = said.iter().filter(|(t, _)| (*from..to).contains(t)).map(|(_, s)| if let Said::State(b) = s { u64::from(*b) } else { 0 }).sum();
        out.push(format!(
            "physics: groundtruth {name} told {:.1}-{:.1} s with the character {}: {} motion event(s) every {} ticks, {} state event(s) every {} ticks ({bytes} bytes)",
            seconds(*from),
            seconds(to),
            if n == 0 { "beside it".to_owned() } else if *distance == 0.0 { "back beside it".to_owned() } else { format!("{distance:.0} m away") },
            motion.len(),
            interval(&motion),
            states.len(),
            interval(&states)
        ));
    }
    out
}

/// A scene's world is the whole world: its trajectory's tiles first, then
/// the bundled list's others, each place once.
#[test]
fn a_scenes_world_has_the_islands_far_from_it() {
    let truth = parse("sw-groundtruth 1\nscenario s\nkind float\nfile f.xml\nspawn 1 0 0 0 0 1 0 0 0 0 1 0 -2000 2 3000 1\nspawn_tick 1\nend_tick 2\nvehicle 9\ntile 0 0 data/tiles/mine.xml\nmotion 1 2 1 1 0 0 0 1 0 0 0\n").unwrap();
    let tiles = world_tiles(&truth);
    assert!(tiles.len() > 1000, "{}", tiles.len());
    assert_eq!(tiles[0], (0, 0, "data/tiles/mine.xml".to_owned()));
    assert_eq!(tiles.iter().filter(|(x, y, _)| (*x, *y) == (0, 0)).count(), 1);
    // The island three tiles from a player's sea spawns that lifts the
    // floor under them to -210 m.
    assert!(tiles.contains(&(-3, 6, "data/tiles/test_tile.xml".to_owned())));
}

/// What a recording's solid rockets were filled with is in the first state
/// block recorded of the vehicle; without one they stay full.
#[test]
fn solid_rockets_have_the_recordings_fuel() {
    use sw_core::state::{Island, Layout, Network};
    let islands = vec![
        Island { kind: Network::Torque, at: 0, len: 4 },
        Island { kind: Network::Rocket, at: 4, len: 8 },
        Island { kind: Network::Rocket, at: 12, len: 8 },
    ];
    let mut layout = Layout::default();
    (layout.block, layout.islands) = (vec![0; 20], islands);
    let mut truth = Truth { vehicle: 9, ..Truth::default() };
    assert_eq!(rocket_fuel(&truth, &layout, 0), None);
    let state = |id, fuel: [u8; 2]| {
        let mut block = vec![0; 20];
        (block[8], block[16]) = (fuel[0], fuel[1]);
        RecordedState { tick: 1, event: 45, vehicle_id: Some(id), block }
    };
    truth.states = vec![state(10, [1, 2]), state(9, [0, 60]), state(9, [5, 5])];
    assert_eq!(rocket_fuel(&truth, &layout, 0), Some(vec![0, 60]));
    assert_eq!(rocket_fuel(&truth, &layout, 1), Some(vec![1, 2]));
    // Of another vehicle, or a block of another length.
    assert_eq!(rocket_fuel(&truth, &layout, 2), None);
    layout.block = vec![0; 24];
    assert_eq!(rocket_fuel(&truth, &layout, 0), None);
}

/// A state recorded as changes is put together from the one at the load.
#[test]
fn changes_make_whole_states() {
    let text = "sw-groundtruth 1\nscenario s\nkind float\nfile a\nspawn 1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1\nspawn_tick 1\nvehicle 9\n\
                motion 1 2 1 1 0 0 0 1 0 0 0\nstate_change 5 9 8 46 0002000000010100000009\nstate_change 6 9 8 46 010100000001\nstate_change 7 10 8 46 010100000001\n";
    let truth = parse(text).unwrap();
    let states = from_changes(&truth, vec![vec![7; 8]]);
    assert_eq!(states.iter().map(|s| (s.tick, s.block.clone())).collect::<Vec<_>>(), [(5, vec![7, 7, 9, 7, 7, 7, 7, 7]), (6, vec![1, 7, 9, 7, 7, 7, 7, 7])]);
}

#[test]
fn trajectory_files_read() {
    let text = "sw-groundtruth 1\nscenario t_drop\nkind drop\nfile data/t.xml\nspawn 1 0 0 0 0 1 0 0 0 0 1 0 -50.5 27.9 -0.5 1\n\
                spawn_tick 596\nend_tick 1400\nvehicle 9\ntile 0 0 data/tiles/island12.xml\ninput 700 seat 0 0 5 -1\n\
                input 710 press 0 1 2 -3 1\ninput 720 buttons 4 0 W\ninput 800 unseat\n\
                motion 1284 1289 3 1 0.0 0.0 0.0 1.0 -50.5 28.8 0.5 2 0 0 0 1 1.0 -0.5 0.9 0\n\
                motion 1289 1294 1 2 0.0 0.0 0.0 1.0 -50.5 28.7 0.5\n";
    let t = parse(text).unwrap();
    assert_eq!((t.name.as_str(), t.kind.as_str(), t.vehicle, t.end_tick), ("t_drop", "drop", 9, 1400));
    assert_eq!(t.tiles, [(0, 0, "data/tiles/island12.xml".to_owned())]);
    assert_eq!(t.spawn[13], 27.9);
    assert_eq!(
        t.inputs,
        [
            (700, Input::Seat { body: 0, voxel: [0, 5, -1] }),
            (710, Input::Press { voxel: [1, 2, -3], pressed: true }),
            (720, Input::Buttons { words: [4, 0], keys: "W".to_owned() }),
            (800, Input::Unseat)
        ]
    );
    // The kind-1 element is the reference; without one, the first.
    assert_eq!(t.motion.len(), 2);
    assert_eq!((t.motion[0].0, t.motion[0].1.at[1], t.motion[1].1.at[1]), (1284, 28.8, 28.7));
    assert_eq!(t.elements.len(), 2);
    assert_eq!(t.elements[0].1.iter().map(|e| e.0).collect::<Vec<_>>(), [1, 2, 0]);
    // What the campaign's scenarios add.
    let more = format!(
        "{text}other data/o.xml 500 1 0 0 0 0 1 0 0 0 0 1 0 1 2 3 1\ninput 900 away 500.0\ninput 590 weather 1.0 0.5 1.0\n\
         state 1300 5 46 00000000\nstate_vehicle 1304 9 5 46 01020304\ndamage 1301 main 0 12.5 1.0\ncontact 1302 other 1 3.0 0.5\nwave 1303 1.0 2.0 0.5\n\
         other_motion 1284 1289 1 1 0 0 0 1 1 2 3\nsetting infinite_batteries 1\nsetting infinite_fuel 1\n\
         setting ceasefire 0\nsetting infinite_ammo 1\n"
    );
    let t = parse(&more).unwrap();
    assert_eq!((t.spawn_tick, t.other_motion, t.infinite_batteries), (596, 1, true));
    assert_eq!(t.infinite_fuel, Some(true));
    assert_eq!((t.ceasefire, t.infinite_ammo), (Some(false), Some(true)));
    assert_eq!((parse(text).unwrap().ceasefire, parse(text).unwrap().infinite_ammo), (None, None));
    let with_clock = parse(&format!("{text}load_tick 660\nother_load_tick 530\nclock 472 470 54470 108000 5 29718\n")).unwrap();
    assert_eq!(with_clock.other_load_tick, Some(530));
    assert_eq!(with_clock.load_tick, Some(660));
    // The file's elapsed 470 is the day tick's; the original's counter is one more.
    assert_eq!(clock_at(with_clock.clock, 660), Some(Clock { elapsed: 659, day_tick: 54658, day_ticks: 108000, month: 5, seed: 29718 }));
    assert_eq!(t.states.len(), 2);
    assert_eq!((t.states[0].tick, t.states[0].event, t.states[0].vehicle_id, t.states[0].block.as_slice()), (1300, 46, None, &[0, 0, 0, 0][..]));
    assert_eq!((t.states[1].tick, t.states[1].event, t.states[1].vehicle_id, t.states[1].block.as_slice()), (1304, 46, Some(9), &[1, 2, 3, 4][..]));
    assert!(state_id_matches_group(t.states[0].vehicle_id, 1, 9));
    assert!(state_id_matches_group(t.states[1].vehicle_id, 0, 9));
    assert!(!state_id_matches_group(t.states[1].vehicle_id, 1, 9));
    assert!(!state_id_matches_group(t.states[1].vehicle_id, 0, 10));
    assert_eq!(t.other.as_ref().map(|o| (o.0.as_str(), o.1, o.2[13])), Some(("data/o.xml", 500, 2.0)));
    assert_eq!(&t.inputs[4..], [(900, Input::Away(500.0)), (590, Input::Weather([1.0, 0.5, 1.0]))]);
    assert_eq!(
        t.said,
        [
            (1300, Said::State(5)),
            (1304, Said::State(5)),
            (1301, Said::Damage { contact: false, other: false, body: 0, amount: 12.5, radius: 1.0 }),
            (1302, Said::Damage { contact: true, other: true, body: 1, amount: 3.0, radius: 0.5 }),
            (1303, Said::Waves([1.0, 2.0, 0.5]))
        ]
    );
    // Held elements: an unchanged one keeps its last pose.
    let theirs: Vec<(i64, &Vec<Element>)> = t.elements.iter().map(|(t, e)| (i64::from(*t), e)).collect();
    let held = held_raw(&theirs, 2000);
    assert_eq!((held.len(), held[1].map(|p| p.at[0])), (3, Some(1.0)));
    assert!(parse("sw-groundtruth 1\nwhat 1\n").is_err());
    assert!(parse("sw-groundtruth 1\nscenario x\n").is_err());
    // A track holds a pose while the body keeps still - no event for longer
    // than was due - and goes straight to the next one from there.
    let p = |y: f64| Pose { at: [0.0, y, 0.0], rot: [0.0, 0.0, 0.0, 1.0] };
    let track = Track::told(&[(2, 2, p(1.0)), (6, 2, p(2.0))], 8);
    assert_eq!(track.0.iter().map(|p| p.at[1]).collect::<Vec<_>>(), [1.0, 1.0, 1.0, 1.0, 1.0, 1.5, 2.0, 2.0]);
    assert_eq!(track.settled(7), 6);
    // A climb of 60 m/s told every 100 ticks reads as 60 m/s, not as the
    // 100 m of one step.
    let climbing = Track::told(&(0..5).map(|k| (100 * k, 100, p(100.0 * k as f64))).collect::<Vec<_>>(), 401);
    assert!((climbing.climb(0, 400) - 60.0).abs() < 1e-9);
    // A quarter turn about y is 90 degrees of heading.
    let s = std::f32::consts::FRAC_1_SQRT_2;
    assert!((heading([0.0, s, 0.0, s]) - 90.0).abs() < 1e-4);
    assert!((angle([0.0, s, 0.0, s], [0.0, 0.0, 0.0, 1.0]) - 90.0).abs() < 1e-3);
}

/// Every trajectory file in `SW_TRUTH`, run in our physics (`SW_GAME_ROM`)
/// and held against the original's: prints, checks only that it runs.
#[test]
fn our_physics_against_the_originals_recordings() {
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else {
        eprintln!("SW_TRUTH and SW_GAME_ROM are not both set: nothing compared");
        return;
    };
    // One recording of the folder, by its file's name without `.traj`.
    let only = std::env::var("SW_TRUTH_FILE").ok();
    let aside: Vec<f64> = std::env::var("SW_SPAWN_ASIDE").ok().map(|v| v.split(',').map(|v| v.parse().unwrap()).collect()).unwrap_or_default();
    let mut files: Vec<std::path::PathBuf> = std::fs::read_dir(&folder)
        .unwrap_or_else(|e| panic!("{folder}: {e}"))
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|e| e == "traj"))
        .filter(|p| only.as_deref().is_none_or(|only| p.file_stem().is_some_and(|n| n == only)))
        .collect();
    files.sort();
    assert!(!files.is_empty(), "no .traj files in {folder}");
    if !of_today() && std::env::var("SW_OLD_DEFINITIONS").is_err() {
        eprintln!("physics: SW_OLD_DEFINITIONS is not set: v1.15.33's gas tanks float vehicles recorded before it");
    }
    for file in &files {
        let text = std::fs::read_to_string(file).unwrap();
        let name = file.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
        let mut truth = match parse(&text) {
            Ok(truth) => truth,
            Err(e) => {
                eprintln!("physics: {name}: not read: {e}");
                continue;
            }
        };
        // How much ours scatters by itself: spawned this many metres aside.
        for (at, by) in truth.spawn.iter_mut().skip(12).zip(&aside) {
            *at += by;
        }
        let started = std::time::Instant::now();
        // A scenario the recording has no motion for, or that cannot be
        // run here, is said and left: the others are still compared.
        // Afloat and driven ones also on the least breeze's waves (the
        // original's recordings are on waves).
        // And with the forces on the hull's faces, and without.
        for (waves, skin) in [(false, false), (false, true), (true, false), (true, true)] {
            let afloat = truth.kind == "float" || truth.kind == "drive";
            if waves && !afloat {
                continue;
            }
            // `SW_LIVE_ONLY=1`: only as a live server runs (skin, and
            // waves for what is on the sea).
            if std::env::var("SW_LIVE_ONLY").is_ok() && (waves != afloat || !skin) {
                continue;
            }
            let compared = match compare(&truth, Path::new(&rom), Path::new(&folder), waves, skin) {
                Ok(compared) => compared,
                Err(e) => {
                    eprintln!("physics: {}: not compared: {e}", file.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default());
                    continue;
                }
            };
            for line in &compared.lines {
                eprintln!("{line}");
            }
        }
        eprintln!("physics: groundtruth {} took {} ms", truth.name, started.elapsed().as_millis());
    }
}

/// The vehicles our spawn cuts each recorded document into, against what
/// the original's recording shows of its own: the lengths of the state
/// blocks it sent (`state` lines, every vehicle of the spawn's), beside
/// ours vehicle by vehicle. With `SW_GAME_ROM` and `SW_TRUTH`; prints
/// counts only (the players' vehicles are not ours to show). And what it
/// costs: the cut off the tick, and on the tick the vehicles' states made,
/// taken into the physics and ticked once.
#[test]
fn the_vehicles_a_spawn_makes_against_the_originals() {
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else {
        eprintln!("SW_TRUTH and SW_GAME_ROM are not both set: nothing compared");
        return;
    };
    let rom = Path::new(&rom);
    let mut files: Vec<std::path::PathBuf> = std::fs::read_dir(&folder).unwrap().flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "traj")).collect();
    files.sort();
    let mut done = sw_core::hash::HashSet::default();
    for file in &files {
        let text = std::fs::read_to_string(file).unwrap();
        let get = |key: &str| text.lines().find(|l| l.split(' ').next() == Some(key)).map(|l| l.split(' ').skip(1).collect::<Vec<_>>().join(" "));
        let (Some(name), Some(doc)) = (get("scenario"), get("file")) else { continue };
        let mut lengths: std::collections::BTreeMap<usize, usize> = std::collections::BTreeMap::new();
        for line in text.lines().filter(|l| l.starts_with("state ")) {
            // state <tick> <length of the event> <event> <the whole block, hex>
            if let Some(hex) = line.split(' ').nth(4) {
                *lengths.entry(hex.len() / 2).or_default() += 1;
            }
        }
        let Ok(document) = vehicle_text(&doc, rom, Path::new(&folder)) else {
            eprintln!("physics: cut {name}: no document");
            continue;
        };
        if !done.insert((document.len(), lengths.clone())) {
            continue;
        }
        let mut catalog = definitions(rom);
        let started = std::time::Instant::now();
        let Ok(cut) = Definition::cut(&document, Some(&mut catalog)) else {
            eprintln!("physics: cut {name}: does not read");
            continue;
        };
        let read = started.elapsed();
        let ours: Vec<usize> = cut.iter().map(|d| d.state.as_ref().map_or(0, |s| s.block.len())).collect();
        // Every length the original sent of a whole state (event 45 or a
        // telling of all of it) that is one of ours, and those that are not.
        let matched: Vec<usize> = lengths.keys().copied().filter(|l| ours.contains(l)).collect();
        let unmatched: Vec<usize> = lengths.keys().copied().filter(|l| !ours.contains(l)).collect();
        let unsent = sorted_distinct(&ours).into_iter().filter(|l| !lengths.contains_key(l)).count();
        let bodies: usize = cut.iter().map(|d| d.bodies.len()).sum();
        let mut sorted = ours.clone();
        sorted.sort_unstable();
        sorted.dedup();
        eprintln!(
            "physics: cut {name}: {} body(ies) into {} vehicle(s), read in {} ms; our state lengths {} distinct ({}..{}); of the original's {} distinct block lengths {} are among ours, {} not; {} of ours the recording has no block of",
            bodies,
            cut.len(),
            read.as_millis(),
            sorted.len(),
            sorted.first().copied().unwrap_or(0),
            sorted.last().copied().unwrap_or(0),
            lengths.len(),
            matched.len(),
            unmatched.len(),
            unsent
        );
        if !unmatched.is_empty() {
            eprintln!("physics: cut {name}: the original's lengths not among ours: {unmatched:?}; ours: {sorted:?}");
        }
        // On the tick.
        let started = std::time::Instant::now();
        let spawn = text.lines().find(|l| l.starts_with("spawn ")).map(|l| l.split(' ').skip(1).filter_map(|v| v.parse().ok()).collect::<Vec<f64>>()).unwrap_or_default();
        let spawn = if spawn.len() == 16 { spawn } else { vec![1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 5.0, 0.0, 1.0] };
        let mut vehicles: Vec<Vehicle> = cut
            .into_iter()
            .enumerate()
            .map(|(n, definition)| {
                let mut v = placed(definition, &spawn, 10 + n as u32, false);
                v.state = v.definition.state.take().map(|layout| crate::vehicle::VehicleState::new(layout, v.logic.as_ref()));
                v
            })
            .collect();
        let made = started.elapsed();
        let mut physics = Physics::new(None, Vec::new());
        let started = std::time::Instant::now();
        for vehicle in &mut vehicles {
            physics.add(vehicle);
        }
        let added = started.elapsed();
        let mut ticks = Vec::new();
        let mut world = 0.0;
        for tick in 1..=120u32 {
            let started = std::time::Instant::now();
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            ticks.push(started.elapsed().as_secs_f64() * 1000.0);
            let [water, rest] = physics.spent();
            world += (water + rest).as_secs_f64() * 1000.0 / 120.0;
        }
        let mean = ticks[1..].iter().sum::<f64>() / (ticks.len() - 1) as f64;
        let worst = ticks[1..].iter().copied().fold(0.0, f64::max);
        eprintln!(
            "physics: cut {name}: on the tick, states made in {:.1} ms, taken into the physics in {:.1} ms; the first tick {:.1} ms, then {mean:.1} ms a tick (worst {worst:.1}), of which the world's step {world:.1}",
            made.as_secs_f64() * 1000.0,
            added.as_secs_f64() * 1000.0,
            ticks[0]
        );
    }
}

fn sorted_distinct(v: &[usize]) -> Vec<usize> {
    let mut v = v.to_vec();
    v.sort_unstable();
    v.dedup();
    v
}

/// The floating and driven scenarios in `SW_TRUTH` (with `SW_GAME_ROM`),
/// skin forces on, on a flat sea, under rapier and under Bullet: the lines
/// that say how fast they sink, how they rest and how fast they go. For
/// checking the water's port against the recordings.
/// Each body's water of the first vehicle of each recording in `SW_TRUTH`
/// (with `SW_GAME_ROM`): whether it is active, its `n`, the cube's area
/// against its skin's (`B+1948 > B+1944`: compact, so `D` 0.2 in the air),
/// its cells. Prints.
#[test]
#[ignore = "for checking: run with --ignored"]
fn water_of_the_recordings_bodies() {
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else { return };
    let mut files: Vec<std::path::PathBuf> = std::fs::read_dir(&folder).unwrap().flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "traj")).collect();
    files.sort();
    let mut seen = sw_core::hash::HashSet::default();
    for file in &files {
        let Ok(truth) = parse(&std::fs::read_to_string(file).unwrap()) else { continue };
        if !seen.insert(truth.file.clone()) {
            continue;
        }
        let Ok(weighed) = weighed_file(&truth.file, Path::new(&rom), Path::new(&folder)) else { continue };
        let Some(hull) = sw_core::hull::Hull::of(&weighed) else { continue };
        for w in &hull.waters {
            let n = (w.skin.entries as f64 - 2.0).max(1.0);
            let cube = 0.9 * 6.0 * (n.cbrt() * 0.25).powi(2);
            eprintln!(
                "physics: water of {} body {}: {:.0} kg, active {}, down {}, cells {:.1}, n {}, cube {cube:.2} m2 against skin {:.2} m2 ({} faces): {}",
                truth.name,
                w.body,
                w.mass,
                w.active(),
                w.down,
                w.tree.amount(),
                w.skin.entries,
                w.skin.area,
                w.skin.faces,
                if cube as f32 > w.skin.area { "compact, D 0.2 out of the water" } else { "D kept, 0 -> 0.1" }
            );
        }
    }
}

/// For the recordings of `SW_TRUTH` whose name holds `SW_ONLY`: each body's
/// water upright at the level where the water carries the vehicle's weight
/// (the mass-ratio rule's `g` and `k` per body), its lift, the moments of
/// lift, weight and tanks about the centre of mass across x and z, and how
/// far the vehicle's solid voxels and displaced cells are from mirror images
/// of themselves across x and z. Prints.
#[test]
#[ignore = "for checking: run with --ignored"]
fn water_moments_of_a_recording() {
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else { return };
    let only = std::env::var("SW_ONLY").unwrap_or_else(|_| "scene_1,scene_2".to_owned());
    let mut files: Vec<std::path::PathBuf> = std::fs::read_dir(&folder).unwrap().flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "traj")).collect();
    files.sort();
    let mut seen = sw_core::hash::HashSet::default();
    for file in &files {
        let Ok(truth) = parse(&std::fs::read_to_string(file).unwrap()) else { continue };
        if !only.split(',').any(|o| truth.name.contains(o)) || !seen.insert(truth.file.clone()) {
            continue;
        }
        let Ok(weighed) = weighed_file(&truth.file, Path::new(&rom), Path::new(&folder)) else { continue };
        let Some(hull) = sw_core::hull::Hull::of(&weighed) else { continue };
        let name = &truth.name;
        let (rule, _) = sw_core::joint::mass_ratio(&weighed.iter().map(|b| Some(f64::from(b.mass))).collect::<Vec<_>>(), &[]);
        let total: f64 = weighed.iter().map(|b| f64::from(b.mass)).sum();
        let com = hull.centre;
        let tanks: f64 = weighed.iter().flat_map(|b| &b.carried).map(|(_, n)| f64::from(*n)).sum();
        // The level (in the grid's y, metres) at which the lift carries
        // the weight and the tanks, the vehicle upright.
        let lift_at = |level: f64| -> Vec<(f64, [f64; 3])> {
            hull.waters
                .iter()
                .zip(&rule)
                .map(|(w, (m, g))| {
                    let k = 1000.0 / sw_core::space::water_density(*m);
                    let under = w.tree.under([0.0; 3], [0.0, -level, 0.0], [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], &sw_core::buoyancy::Flat(0.0));
                    let lift = g * 10.0 * 1000.0 / k * under.cells * 0.015625;
                    let at = if under.cells > 0.0 { [under.moment[0] / under.cells, under.moment[1] / under.cells + level, under.moment[2] / under.cells] } else { [0.0; 3] };
                    (lift, at)
                })
                .collect()
        };
        let weight = total * 10.0 + tanks;
        let (mut lo, mut hi) = (-100.0f64, 100.0f64);
        for _ in 0..60 {
            let mid = (lo + hi) / 2.0;
            let lift: f64 = lift_at(mid).iter().map(|(l, _)| l).sum();
            if lift > weight { hi = mid } else { lo = mid }
        }
        let level = (lo + hi) / 2.0;
        let lifts = lift_at(level);
        eprintln!("physics: moments of {name}: {} bodies, {total:.0} kg, tanks {tanks:.0} N, centre of mass {com:.3?}, water level y {level:.3} in the grid", weighed.len());
        let (mut mx, mut mz) = (0.0, 0.0);
        for (i, (w, ((m, g), (lift, at)))) in hull.waters.iter().zip(rule.iter().zip(&lifts)).enumerate() {
            let body = &weighed[i];
            let carried: f64 = body.carried.iter().map(|(_, n)| f64::from(*n)).sum();
            let carried_x: f64 = body.carried.iter().map(|(p, n)| (f64::from(p[0]) - com[0]) * f64::from(*n)).sum();
            let carried_z: f64 = body.carried.iter().map(|(p, n)| (f64::from(p[2]) - com[2]) * f64::from(*n)).sum();
            let wx = (w.centre[0] - com[0]) * w.mass * 10.0;
            let wz = (w.centre[2] - com[2]) * w.mass * 10.0;
            let lx = if *lift > 0.0 { (at[0] - com[0]) * lift } else { 0.0 };
            let lz = if *lift > 0.0 { (at[2] - com[2]) * lift } else { 0.0 };
            // Moments about z come from x offsets, about x from z offsets.
            mx += lx - wx - carried_x;
            mz += lz - wz - carried_z;
            eprintln!(
                "physics: moments of {name} body {i}: {:.0} kg -> m' {m:.0} g {g:.3}; centre {:.2?}; cells {:.1} ({} compartment cells), lift {lift:.0} N at {at:.2?}; tanks {carried:.0} N; x-arm moments lift {lx:.0} weight {:.0} tanks {carried_x:.0}; z-arm lift {lz:.0} weight {:.0} tanks {carried_z:.0} N m",
                w.mass,
                w.centre,
                w.tree.amount(),
                w.compartments.len(),
                -wx,
                -wz
            );
        }
        eprintln!("physics: moments of {name}: net moment from x offsets {mx:.0} N m, from z offsets {mz:.0} N m (upright, at the level that carries it)");
        // Mirror images: for the solid voxels and the displaced cells,
        // across the middle of the solid voxels' box along x and along z.
        let solid: Vec<[i32; 3]> = weighed.iter().flat_map(|b| b.solid.iter().map(|s| s.position)).collect();
        let cells: Vec<[i32; 3]> = weighed.iter().flat_map(|b| b.displaced.iter().flatten().map(|(c, _)| *c)).collect();
        for axis in [0usize, 2] {
            let lo = solid.iter().map(|c| c[axis]).min().unwrap_or(0);
            let hi = solid.iter().map(|c| c[axis]).max().unwrap_or(0);
            let mirror = |c: &[i32; 3]| { let mut m = *c; m[axis] = lo + hi - c[axis]; m };
            let count = |set: &[[i32; 3]]| {
                let all: sw_core::hash::HashSet<[i32; 3]> = set.iter().copied().collect();
                let missing: Vec<&[i32; 3]> = set.iter().filter(|c| !all.contains(&mirror(c))).collect();
                let side = missing.iter().filter(|c| 2 * c[axis] > lo + hi).count();
                (missing.len(), side, set.len())
            };
            let (sm, sp, sn) = count(&solid);
            let (cm, cp, cn) = count(&cells);
            // `SW_MOMENTS_CELLS=1`: each displaced cell without a mirror.
            if std::env::var("SW_MOMENTS_CELLS").is_ok() {
                let all: sw_core::hash::HashSet<[i32; 3]> = cells.iter().copied().collect();
                for c in cells.iter().filter(|c| !all.contains(&mirror(c))) {
                    eprintln!("physics: moments of {name}: across {axis} unmirrored displaced {} {} {}", c[0], c[1], c[2]);
                }
            }
            eprintln!("physics: moments of {name}: across {}: solid {sm} of {sn} without a mirror ({sp} on the + side), displaced {cm} of {cn} without a mirror ({cp} on the + side)", if axis == 0 { "x" } else { "z" });
        }
        // The lowest layers of the heaviest body: its displaced cells and
        // its solid voxels, how many, their mean x and z and their extent.
        if let Some(heaviest) = (0..weighed.len()).max_by(|a, b| weighed[*a].mass.total_cmp(&weighed[*b].mass)) {
            let body = &weighed[heaviest];
            let cells: Vec<([i32; 3], u8)> = body.displaced.clone().unwrap_or_default();
            let low = cells.iter().map(|(c, _)| c[1]).min().unwrap_or(0);
            for y in low..low + 30 {
                let layer = |set: &mut dyn Iterator<Item = ([i32; 3], f64)>| {
                    let (mut n, mut sx, mut sz, mut lo, mut hi, mut minus, mut plus) = (0.0, 0.0, 0.0, i32::MAX, i32::MIN, 0.0, 0.0);
                    for (c, w) in set {
                        if c[1] == y {
                            n += w;
                            sx += w * f64::from(c[0]);
                            sz += w * f64::from(c[2]);
                            lo = lo.min(c[0]);
                            hi = hi.max(c[0]);
                            if c[0] < 0 { minus += w } else if c[0] > 0 { plus += w }
                        }
                    }
                    if n > 0.0 { format!("{n:.1} at x {:.2} z {:.2} (x {lo}..{hi}, {minus:.0} at -x, {plus:.0} at +x)", sx / n * 0.25, sz / n * 0.25) } else { "none".to_owned() }
                };
                let displaced = layer(&mut cells.iter().map(|(c, h)| (*c, f64::from(*h) / 2.0)));
                let solid = layer(&mut body.solid.iter().map(|s| (s.position, 1.0)));
                eprintln!("physics: moments of {name} body {heaviest} layer y {:.2}: displaced {displaced}; solid {solid}", f64::from(y) * 0.25);
            }
        }
        // The static heel: turned about the grid's z (roll) and x (pitch)
        // by an angle, held at the height where the lift carries the
        // weight, the moment of lift and weight about the centre of mass
        // about that axis - by the original's walk to each body's depth
        // limit and by every cell.
        let voxel = 0.25f64;
        for axis in [2usize, 0] {
            for step in -8..=8 {
                let angle = f64::from(step) * 2.5f64.to_radians() * if axis == 2 { 1.0 } else { 0.4 };
                let (s, c) = angle.sin_cos();
                let turn = if axis == 2 { [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]] } else { [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]] };
                let apply = |p: [f64; 3]| [0, 1, 2].map(|i| turn[i][0] * p[0] + turn[i][1] * p[1] + turn[i][2] * p[2]);
                let lifts = |y: f64, coarse: u32| -> (f64, f64, u32) {
                    let (mut total, mut moment, mut deepest) = (0.0, 0.0, 0);
                    for (w, (m, g)) in hull.waters.iter().zip(&rule) {
                        let largest = w.bounds.map_or(0.0, |(lo, hi)| {
                            let half = [0, 1, 2].map(|i| f64::from(hi[i] - lo[i] + 1) * voxel / 2.0);
                            (0..3).map(|i| 2.0 * (0..3).map(|j| turn[i][j].abs() * half[j]).sum::<f64>()).fold(0.0, f64::max)
                        });
                        let limit = sw_core::buoyancy::depth_limit(largest).saturating_sub(coarse.saturating_sub(1));
                        deepest = deepest.max(limit.min(99));
                        let under = if coarse > 0 {
                            w.tree.under_limited(com, [0.0, y, 0.0], turn, &sw_core::buoyancy::Flat(0.0), limit)
                        } else {
                            w.tree.under(com, [0.0, y, 0.0], turn, &sw_core::buoyancy::Flat(0.0))
                        };
                        if under.cells > 0.0 {
                            let lift = g * 10.0 * sw_core::space::water_density(*m) * under.cells * voxel.powi(3);
                            let at = under.moment.map(|v| v / under.cells);
                            total += lift;
                            // About the axis: the arm across it.
                            moment += lift * if axis == 2 { at[0] } else { -at[2] };
                        }
                    }
                    for w in &hull.waters {
                        let d = apply([0, 1, 2].map(|i| w.centre[i] - com[i]));
                        moment -= w.mass * 10.0 * if axis == 2 { d[0] } else { -d[2] };
                    }
                    (total, moment, deepest)
                };
                let mut row = format!("{:.1} deg:", angle.to_degrees());
                for coarse in [1u32, 2, 0] {
                    let (mut lo, mut hi) = (-100.0f64, 100.0f64);
                    for _ in 0..50 {
                        let mid = (lo + hi) / 2.0;
                        if lifts(mid, coarse).0 > weight { lo = mid } else { hi = mid }
                    }
                    let (_, moment, deepest) = lifts((lo + hi) / 2.0, coarse);
                    row += &format!(" {} {:.0} kN m at y {:.2}{}", ["cells", "walk", "walk-1"][coarse as usize], moment / 1000.0, (lo + hi) / 2.0, if coarse > 0 { format!(" (limit {deepest})") } else { String::new() });
                }
                eprintln!("physics: moments of {name}: heel about grid {} {row}", if axis == 2 { "z" } else { "x" });
            }
        }
    }
}

/// For the recordings of `SW_TRUTH` whose name holds `SW_ONLY` (default the
/// heavy ship): the vehicle spawned as the recording has it and left alone;
/// every second its height and roll, and what its class-18 plates (wings,
/// rudders, keels) pushed in the last tick: how many, how many of them sit
/// in a closed compartment, the sum of their forces and of their moments
/// about the reference body's centre of mass. Prints.
#[test]
#[ignore = "for checking: run with --ignored"]
fn water_plates_of_a_recording() {
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else { return };
    let only = std::env::var("SW_ONLY").unwrap_or_else(|_| "scene_1,scene_2".to_owned());
    for file in &truth_files(&folder) {
        let Ok(truth) = parse(&std::fs::read_to_string(file).unwrap()) else { continue };
        if !only.split(',').any(|o| truth.name.contains(o)) {
            continue;
        }
        let mut physics = Physics::new(Some(Path::new(&rom).to_path_buf()), world_tiles(&truth));
        let mut vehicles = Vec::new();
        for (n, definition) in vehicle_file(&truth.file, Path::new(&rom), Path::new(&folder)).unwrap().into_iter().enumerate() {
            let mut vehicle = placed(definition, &truth.spawn, truth.vehicle + n as u32, truth.infinite_batteries);
            physics.add(&mut vehicle);
            vehicles.push(vehicle);
        }
        // The cut: each vehicle's bodies (`unique_id`), mass and pieces,
        // and its rigid bodies' mass and inertia as Bullet holds them.
        eprintln!("physics: plates of {}: cut into {} vehicle(s)", truth.name, vehicles.len());
        for vehicle in &vehicles {
            let d = &vehicle.definition;
            let pieces: Vec<Vec<usize>> = d.assembly.as_ref().map(|a| a.pieces.iter().map(|p| p.bodies.clone()).collect()).unwrap_or_default();
            let masses: Vec<String> = d.hull.as_ref().map(|h| h.waters.iter().map(|w| format!("{:.0}", w.mass)).collect()).unwrap_or_default();
            eprintln!(
                "physics: plates of {}: vehicle {} bodies {:?} mass {:.0} body masses {:?} centre {:.2?} pieces {:?} inertia {:?}",
                truth.name,
                vehicle.id,
                d.body_ids,
                d.mass,
                masses,
                d.centres.first(),
                pieces,
                physics.inertias(vehicle.id)
            );
        }
        let parts = vehicles[0].definition.moving_parts;
        // `SW_EVERY` ticks between the lines (150), `SW_TICKS` in all (1500).
        let every: u32 = std::env::var("SW_EVERY").ok().and_then(|s| s.parse().ok()).unwrap_or(150).max(1);
        let ticks: u32 = std::env::var("SW_TICKS").ok().and_then(|s| s.parse().ok()).unwrap_or(1500);
        let mut before: Option<(u32, f64)> = None;
        // What working out the water costs, a tick on average.
        let mut water = std::time::Duration::ZERO;
        for tick in 1..=ticks {
            physics.sea_step(LEAST_BREEZE, tick);
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            water += physics.spent()[0];
            if tick == ticks {
                eprintln!("physics: plates of {}: the water took {:.2} ms a tick over {ticks} ticks", truth.name, water.as_secs_f64() * 1000.0 / f64::from(ticks));
            }
            if tick % every != 0 && tick != 60 {
                continue;
            }
            let Some(pose) = reference(&vehicles[0].motion(tick, parts)) else { continue };
            let (pitch, roll) = attitude(pose.rot);
            if let Some((t0, r0)) = before {
                eprintln!("physics: plates of {} at {:.2} s: roll rate {:.3} deg/s", truth.name, f64::from(tick) / 60.0, (roll - r0) * 60.0 / f64::from(tick - t0));
            }
            before = Some((tick, roll));
            let Some(logic) = vehicles[0].logic.as_ref() else { continue };
            let train = logic.drive();
            let inside = train.rudders.iter().filter(|r| r.inside).count();
            let (mut force, mut moment, mut count) = ([0.0f64; 3], [0.0f64; 3], 0);
            for push in train.pushes() {
                let f = push.force.map(f64::from);
                let r = [0, 1, 2].map(|i| push.at[i] - pose.at[i]);
                for i in 0..3 {
                    force[i] += f[i];
                }
                moment[0] += r[1] * f[2] - r[2] * f[1];
                moment[1] += r[2] * f[0] - r[0] * f[2];
                moment[2] += r[0] * f[1] - r[1] * f[0];
                count += 1;
            }
            // The reference body's own water where the world has it now:
            // its lift by the original's walk and its point, against its
            // weight.
            let lift = vehicles[0].definition.assembly.as_ref().and_then(|a| {
                let water = a.pieces.iter().flat_map(|p| &p.hull.waters).max_by(|x, y| x.mass.total_cmp(&y.mass))?;
                let [x, y, z, w] = pose.rot.map(f64::from);
                let turn = [
                    [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
                    [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
                    [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
                ];
                let half = water.bounds.map(|(lo, hi)| [0, 1, 2].map(|i| f64::from(hi[i] - lo[i] + 1) * 0.125))?;
                let largest = (0..3).map(|i| 2.0 * (0..3).map(|j| turn[i][j].abs() * half[j]).sum::<f64>()).fold(0.0, f64::max);
                let limit = sw_core::buoyancy::depth_limit(largest);
                let under = water.tree.under_limited(water.centre, pose.at, turn, &sw_core::buoyancy::Flat(0.0), limit);
                let exact = water.tree.under(water.centre, pose.at, turn, &sw_core::buoyancy::Flat(0.0));
                Some(format!(
                    "limit {limit}: {:.0} cells at {:.2?} from the centre of mass (every cell: {:.0} at {:.2?})",
                    under.cells,
                    [0, 1, 2].map(|i| under.moment[i] / under.cells.max(1e-9) - pose.at[i]),
                    exact.cells,
                    [0, 1, 2].map(|i| exact.moment[i] / exact.cells.max(1e-9) - pose.at[i])
                ))
            });
            eprintln!(
                "physics: plates of {} at {:.2} s: y {:.3} pitch {pitch:.2} roll {roll:.2}; drive ticked {}; {} plate(s), {inside} inside; {count} push(es): force {:.0?} N, moment {:.0?} N m",
                truth.name,
                f64::from(tick) / 60.0,
                pose.at[1],
                train.ticked(),
                train.rudders.len(),
                force,
                moment
            );
            eprintln!("physics: plates of {} at {:.2} s: its water {}", truth.name, f64::from(tick) / 60.0, lift.unwrap_or_default());
            // The propellers: speed, pitch, whether in a compartment; and
            // the torque islands that turn fastest.
            let props: Vec<String> = train.propellers.iter().map(|p| format!("{:.1} rps p {:.2}+{:.2}{}", p.state.prop_vel, p.state.blade_pitch, p.state.collective, if p.inside { " inside" } else { "" })).collect();
            let mut rps: Vec<f32> = train.net.islands.iter().map(|i| i.rps).collect();
            rps.sort_by(|a, b| b.abs().total_cmp(&a.abs()));
            rps.truncate(8);
            eprintln!("physics: plates of {} at {:.2} s: {} propeller(s): {}; fastest torque islands {:.1?}", truth.name, f64::from(tick) / 60.0, props.len(), props.join(", "), rps);
            if tick == 600 || tick == 1500 {
                let island = |slot: u32| train.net.slots.get(slot as usize).map(|s| s.island).filter(|i| (*i as usize) < train.net.islands.len());
                let at = |slot: u32| island(slot).map_or("-".to_owned(), |i| format!("i{i} {:.1}", train.net.islands[i as usize].rps));
                // The microprocessors that feed the propellers' clutches:
                // their slots' values and their scripts.
                if let Ok(wanted) = std::env::var("SW_CHIPS").or_else(|_| Ok::<_, ()>("179,9,8".to_owned())) {
                    let (bools, numbers, _) = logic.values();
                    for k in wanted.split(',').filter_map(|k| k.parse::<usize>().ok()) {
                        let Some(chip) = logic.chips().get(k) else { continue };
                        let [b, f, _] = chip.slot_counts();
                        let [pb, pf, _] = chip.places();
                        let bv: Vec<u8> = (0..b as u32).map(|i| u8::from(bools[(pb + i) as usize])).collect();
                        let fv: Vec<String> = (0..f as u32).map(|i| format!("{:.3}", numbers[(pf + i) as usize])).collect();
                        eprintln!("physics: plates of {} chip{k}: bools {bv:?} numbers {fv:?}; {} script(s)", truth.name, chip.scripts().len());
                        for (kind, first, count) in [(0usize, pb, b), (1, pf, f)] {
                            for i in 0..count as u32 {
                                let place = first + i;
                                let Some((from, _)) = logic.link_places()[kind].iter().find(|(_, to)| *to == place) else { continue };
                                let src = match logic.chips().iter().position(|c| (c.places()[kind]..c.places()[kind] + c.slot_counts()[kind] as u32).contains(from)) {
                                    Some(c) => format!("chip{c} slot {}", from - logic.chips()[c].places()[kind]),
                                    None => match logic.owner(kind, *from) {
                                        Some((bb, cc)) => format!("body {bb} {:?}", vehicles[0].definition.component_plans.get(bb as usize).and_then(|p| p.get(cc as usize)).map(|p| p.definition.clone())),
                                        None => format!("place {from}"),
                                    },
                                };
                                eprintln!("physics: plates of {} chip{k} {} slot {i} <- {src}", truth.name, ["bool", "number"][kind]);
                            }
                        }
                    }
                }
                for (k, p) in train.propellers.iter().enumerate() {
                    eprintln!("physics: plates of {} prop {k} body {} slot {}", truth.name, p.body, at(p.slot));
                }
                for (k, g) in train.gears.iter().enumerate() {
                    let s = |n: usize| train.net.slots.get(g.slots[n] as usize).map_or("-".to_owned(), |s| format!("{} f {:.2} r {:.2}", at(g.slots[n]), s.factor, s.ratio));
                    // Its number input now, and who feeds that place.
                    let fed = logic.link_places()[1].iter().find(|(_, to)| *to == g.input).map(|(from, _)| *from);
                    let feeder = fed.map_or("unfed".to_owned(), |from| {
                        let chip = logic.chips().iter().position(|c| (c.places()[1]..c.places()[1] + c.slot_counts()[1] as u32).contains(&from));
                        match (chip, logic.owner(1, from)) {
                            (Some(k), _) => format!("chip{k} slot {}", from - logic.chips()[k].places()[1]),
                            (None, Some((b, c))) => format!("body {b} component {c} {:?}", vehicles[0].definition.component_plans.get(b as usize).and_then(|p| p.get(c as usize)).map(|p| p.definition.clone())),
                            (None, None) => format!("place {from}"),
                        }
                    });
                    eprintln!("physics: plates of {} gear {k} kind {}: {} | {}; input {:.3} from {feeder}", truth.name, g.kind, s(0), s(1), logic.number(g.input));
                }
            }
            // What the hull's compartments hold, and what that weighs.
            // One line each (the test scripts cut long lines), on the
            // first and the last line's tick.
            if tick == 60 || tick + every > ticks {
                for (n, c) in train.fluids.compartments.iter().enumerate() {
                    eprintln!(
                        "physics: plates of {} at {:.2} s: compartment {n} body {} at {:.1?}: {:.1}/{:.1} liquid {:.2} gas {:.2}",
                        truth.name,
                        f64::from(tick) / 60.0,
                        c.body,
                        c.centre,
                        c.v.total,
                        c.v.cap,
                        c.v.liquid(),
                        c.v.gas()
                    );
                }
            }
        }
    }
}

#[test]
#[ignore = "for checking: run with --ignored"]
fn water_against_the_recordings() {
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else {
        eprintln!("SW_TRUTH and SW_GAME_ROM are not both set: nothing compared");
        return;
    };
    let mut files: Vec<std::path::PathBuf> = std::fs::read_dir(&folder).unwrap().flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "traj")).collect();
    files.sort();
    for file in &files {
        let Ok(truth) = parse(&std::fs::read_to_string(file).unwrap()) else { continue };
        if truth.kind != "float" && truth.kind != "drive" {
            continue;
        }
        use sw_core::space::Backend;
        for backend in [Backend::Rapier, Backend::Bullet] {
            match sw_core::space::with_backend(backend, || compare(&truth, Path::new(&rom), Path::new(&folder), false, true)) {
                Ok(compared) => {
                    for line in compared.lines.iter().filter(|l| {
                        ["fastest down", "speed m/s", " rest at ", "mean over", " body: ", "pieces:", "deg/s"].iter().any(|k| l.contains(k))
                    }) {
                        eprintln!("{}", line.replacen("physics: ", &format!("physics: [{backend:?}] "), 1));
                    }
                }
                Err(e) => eprintln!("physics: {}: not compared: {e}", truth.name),
            }
        }
    }
}

/// The vehicles that drove on the sea floor (`*_drive2`): their speed with
/// the water's pressure and suction, and its viscous drag, scaled. Prints;
/// for fitting the forces on a hull wholly under water.
#[test]
#[ignore = "for fitting: run with --ignored"]
fn submerged_drives_under_fits() {
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else {
        eprintln!("SW_TRUTH and SW_GAME_ROM are not both set: nothing compared");
        return;
    };
    let mut files: Vec<std::path::PathBuf> = std::fs::read_dir(&folder).unwrap().flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "traj")).collect();
    files.sort();
    use std::sync::atomic::Ordering::Relaxed;
    for file in &files {
        let Ok(truth) = parse(&std::fs::read_to_string(file).unwrap()) else { continue };
        if !truth.name.contains("drive2") {
            continue;
        }
        for (pressure, viscous) in [(1.0f32, 1.0f32), (0.4, 1.0), (0.0, 1.0), (1.0, 0.0), (0.0, 0.0)] {
            sw_core::skin::FIT_PRESSURE.store(pressure.to_bits(), Relaxed);
            sw_core::skin::FIT_VISCOUS.store(viscous.to_bits(), Relaxed);
            match compare(&truth, Path::new(&rom), Path::new(&folder), false, true) {
                Ok(compared) => {
                    for line in compared.lines.iter().filter(|l| l.contains("speed m/s") || l.contains(" body: ") || l.contains("pieces:")) {
                        eprintln!("{line} [pressure x{pressure}, viscous x{viscous}]");
                    }
                }
                Err(e) => eprintln!("physics: {}: not compared: {e}", truth.name),
            }
        }
    }
    sw_core::skin::FIT_PRESSURE.store(1.0f32.to_bits(), Relaxed);
    sw_core::skin::FIT_VISCOUS.store(1.0f32.to_bits(), Relaxed);
}

/// The flights of `SW_TRUTH` (`*_fly2`, `*_takeoff2`) with the air on the
/// hull's faces off and on. Prints; for fitting.
#[test]
#[ignore = "for fitting: run with --ignored"]
fn flights_under_each_air_rule() {
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else {
        eprintln!("SW_TRUTH and SW_GAME_ROM are not both set: nothing compared");
        return;
    };
    let mut files: Vec<std::path::PathBuf> = std::fs::read_dir(&folder).unwrap().flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "traj")).collect();
    files.sort();
    let filter = std::env::var("SW_FLIGHTS").unwrap_or_else(|_| "fly2,takeoff2".to_owned());
    for file in &files {
        let Ok(truth) = parse(&std::fs::read_to_string(file).unwrap()) else { continue };
        if !filter.split(',').any(|f| truth.name.contains(f)) {
            continue;
        }
        for faces in [false, true] {
            sw_core::skin::FIT_AIR_FACES.store(faces, std::sync::atomic::Ordering::Relaxed);
            match compare(&truth, Path::new(&rom), Path::new(&folder), false, true) {
                Ok(compared) => {
                    for line in compared.lines.iter().filter(|l| l.contains("from the first press") || l.contains("climb at most") || l.contains("speed m/s")) {
                        eprintln!("{line} [faces {faces}]");
                    }
                }
                Err(e) => eprintln!("physics: {}: not compared: {e}", truth.name),
            }
        }
    }
    sw_core::skin::FIT_AIR_FACES.store(sw_core::skin::AIR_ON_FACES, std::sync::atomic::Ordering::Relaxed);
}

/// The waves our weather gives (event 138's values, `Weather::wave_params`
/// with the game's noise) at the world clock of each wave the original told
/// in the recordings of `SW_TRUTH` whose weather nobody changed: the
/// original's next to ours, and the most they differ. Prints.
#[test]
fn the_waves_our_weather_tells_against_the_originals() {
    // Also into `SW_PRINT_TO` when it names a file.
    let mut said = String::new();
    let mut say = |line: String| {
        eprintln!("{line}");
        said += &line;
        said.push('\n');
    };
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else {
        say(format!("physics: waves told: SW_TRUTH and SW_GAME_ROM are not both set"));
        return;
    };
    let noise = match Noise::load(Path::new(&rom)) {
        Ok(noise) => Arc::new(noise),
        Err(e) => {
            say(format!("physics: waves told: no noise: {e}"));
            return;
        }
    };
    for file in &truth_files(&folder) {
        let Ok(truth) = parse(&std::fs::read_to_string(file).unwrap()) else { continue };
        if truth.inputs.iter().any(|(_, i)| matches!(i, Input::Weather(_))) {
            continue;
        }
        let mut weather = Weather::new(Some(Arc::clone(&noise)));
        let (mut most, mut count, mut sum_orig, mut sum_ours) = (0.0f32, 0, 0.0f32, 0.0f32);
        let mut first = None;
        for (tick, told) in recorded_waves(&truth) {
            let Some(clock) = clock_at(truth.clock, tick) else { continue };
            weather.tick(clock);
            let ours = weather.wave_params();
            let d = ((ours[0] - told[0]).powi(2) + (ours[1] - told[1]).powi(2)).sqrt();
            most = most.max(d);
            count += 1;
            sum_orig += (told[0] * told[0] + told[1] * told[1]).sqrt();
            sum_ours += (ours[0] * ours[0] + ours[1] * ours[1]).sqrt();
            first.get_or_insert((tick, told, ours));
        }
        if first.is_none() {
            say(format!("physics: waves told {}: none compared ({} told, clock {:?})", truth.name, recorded_waves(&truth).len(), truth.clock.map(|c| c.0)));
        }
        if let Some((tick, told, ours)) = first {
            say(format!(
                "physics: waves told {}: {count} event(s), mean |v| original {:.4} ours {:.4}, most apart {most:.4}; at tick {tick} original ({:.4}, {:.4}) ours ({:.4}, {:.4})",
                truth.name,
                sum_orig / count as f32,
                sum_ours / count as f32,
                told[0],
                told[1],
                ours[0],
                ours[1]
            ));
        }
    }
    if let Ok(to) = std::env::var("SW_PRINT_TO") {
        let _ = std::fs::write(to, said);
    }
}

/// The scenarios of `SW_TRUTH` whose recording changed the weather, or is
/// named calm: on the waves the original told (event 138), skin forces on,
/// the defaults otherwise; how they heave, roll, pitch and drift. And what
/// our weather (with the game's noise from `SW_GAME_ROM`) gives the waves
/// under the same sliders, against what the original told.
#[test]
#[ignore = "for fitting: run with --ignored"]
fn floating_in_the_recorded_weather() {
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else {
        eprintln!("SW_TRUTH and SW_GAME_ROM are not both set: nothing compared");
        return;
    };
    let mut files: Vec<std::path::PathBuf> = std::fs::read_dir(&folder).unwrap().flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "traj")).collect();
    files.sort();
    for file in &files {
        let Ok(truth) = parse(&std::fs::read_to_string(file).unwrap()) else { continue };
        let weather = truth.inputs.iter().find_map(|(t, i)| if let Input::Weather(w) = i { Some((*t, *w)) } else { None });
        if weather.is_none() && !truth.name.contains("calm") {
            continue;
        }
        let told = recorded_waves(&truth);
        if let (Some((set, w)), Some((first, said))) = (weather, told.first()) {
            let mut sky = crate::weather::Sky::new(Some(Path::new(&rom)), 0, |_| None);
            sky.weather.override_weather = true;
            sky.weather.set_targets(w[0] as f32, w[1] as f32, w[2] as f32);
            for t in 0..first.saturating_sub(set) {
                sky.tick(sw_core::weather::Clock { elapsed: t, day_tick: 0, day_ticks: 36_000, month: 0, seed: 0 }, t);
            }
            let ours = sky.wave_params();
            let length = |v: [f32; 3]| (v[0] * v[0] + v[1] * v[1]).sqrt();
            eprintln!(
                "physics: groundtruth {} waves {:.1} s after the sliders went to {w:?}: original told ({:.3}, {:.3}), |{:.3}|; our weather ({:.3}, {:.3}), |{:.3}|{}",
                truth.name,
                f64::from(first - set) / 60.0,
                said[0],
                said[1],
                length(*said),
                ours[0],
                ours[1],
                length(ours),
                if sky.calm { " (no noise: calm)" } else { "" }
            );
        }
        for (faces, sign) in [(false, 1), (true, 1), (true, -1)] {
            sw_core::skin::FIT_AIR_FACES.store(faces, std::sync::atomic::Ordering::Relaxed);
            WIND_SIGN.store(sign, std::sync::atomic::Ordering::Relaxed);
            match compare(&truth, Path::new(&rom), Path::new(&folder), true, true) {
                Ok(compared) => {
                    for line in compared.lines.iter().filter(|l| l.contains("on the water")) {
                        eprintln!("{line} [faces {faces}, sign {sign}]");
                    }
                }
                Err(e) => eprintln!("physics: {}: not compared: {e}", truth.name),
            }
        }
        sw_core::skin::FIT_AIR_FACES.store(sw_core::skin::AIR_ON_FACES, std::sync::atomic::Ordering::Relaxed);
    }
}

/// Replays the same inputs and compares each original event-45/46 state block
/// to our serialized block byte for byte, grouped by the class field.
#[test]
fn groundtruth_state_fields() {
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else { return };
    let folder = Path::new(&folder);
    let mut files: Vec<_> = std::fs::read_dir(folder).unwrap().flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "traj")).collect();
    files.sort();
    let mut scenarios = 0usize;
    for path in files {
        let text = std::fs::read_to_string(&path).unwrap();
        let Ok(truth) = parse(&text) else { continue };
        if truth.states.is_empty() && truth.changes.is_empty() {
            continue;
        }
        scenarios += 1;
        match compare_inner(&truth, Path::new(&rom), folder, true, true, true) {
            Ok(compared) => {
                // And how far apart the two runs went (with the waves and
                // the faces, as recorded), for the comparison of positions.
                for line in compared.lines.iter().filter(|line| line.starts_with("state diff ") || line.starts_with("state field ") || line.starts_with("motion told ") || line.contains(" largest apart: ")) {
                    eprintln!("{line}");
                }
            }
            Err(error) => eprintln!("state diff {}: replay failed: {error}", truth.name),
        }
    }
    assert!(scenarios > 0, "{} has no trajectory with recorded state blocks", folder.display());
    eprintln!("state diff: compared {scenarios} scenario(s) from {}", folder.display());
}

/// The aircraft of `SW_TRUTH` (`air_*`): the state blocks the original sent
/// (`state` lines) read with our layout of the vehicle file beside them -
/// the torque islands' speeds, each motor's throttle and speed, each rotor's
/// `prop_vel`, `render_rotation_vel` and collective - beside ours at the same
/// tick (the original's first motion our tick 1), with where each is.
/// Prints, checks nothing.
#[test]
fn groundtruth_air_states() {
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else { return };
    let (folder, rom) = (Path::new(&folder), Path::new(&rom));
    let mut files: Vec<std::path::PathBuf> = std::fs::read_dir(folder).unwrap().flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "traj")).collect();
    files.sort();
    for path in files {
        let text = std::fs::read_to_string(&path).unwrap();
        let Ok(truth) = parse(&text) else { continue };
        if truth.kind != "air" {
            continue;
        }
        let file = {
            let mut p = rom.join(&truth.file);
            if !p.is_file() {
                p = beside_file(&truth.file, folder);
            }
            p
        };
        let doc = String::from_utf8_lossy(&std::fs::read(&file).unwrap()).into_owned();
        let mut catalog = definitions(rom);
        let plan = sw_core::blueprint::Blueprint::parse(&doc).unwrap();
        let layout = match sw_core::state::Layout::of(&doc, &plan, &mut catalog) {
            Ok(layout) => layout,
            Err(e) => {
                eprintln!("vehicle air {}: no layout: {e}", truth.name);
                continue;
            }
        };
        let states: Vec<(u32, Vec<u8>)> = text
            .lines()
            .map(|l| l.split(' ').collect::<Vec<_>>())
            // `state TICK BYTES EVENT HEX` and, with the vehicle's id,
            // `state_vehicle TICK ID BYTES EVENT HEX`.
            .filter_map(|w| match (w[0], w.len()) {
                ("state", 5) => Some((w[1], w[4])),
                ("state_vehicle", 6) => Some((w[1], w[5])),
                _ => None,
            })
            .filter_map(|(tick, hex)| Some((tick.parse().ok()?, (0..hex.len() / 2).map(|i| u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).unwrap_or(0)).collect::<Vec<u8>>())))
            .filter(|(_, b)| b.len() == layout.block.len())
            .collect();
        let head = format!("vehicle air {}", truth.name);
        if states.is_empty() {
            eprintln!("{head}: no state block as long as our layout ({} bytes)", layout.block.len());
            continue;
        }
        // A block is made of the changes the original sent applied to
        // nothing when the recording missed its first: a number that only
        // changed in its lower bytes since lacks its top byte. Such a one is
        // taken as between 8 and 32 (top byte 0x41): right for the speeds
        // of these aircraft's islands, motors and rotors, which stay there.
        let f32_at = |b: &[u8], at: usize| {
            let v = [b[at], b[at + 1], b[at + 2], b[at + 3]];
            if v[3] == 0 && (v[0] | v[1] | v[2]) != 0 {
                f32::from_le_bytes([v[0], v[1], v[2], 0x41])
            } else {
                f32::from_le_bytes(v)
            }
        };
        let first = truth.motion[0].0;
        let mut vehicles = vec![{
                let definition = vehicle_file(&truth.file, rom, folder).unwrap().remove(0);
                let infinite = ran_on_infinite_batteries(&truth, &definition);
                placed(definition, &truth.spawn, truth.vehicle, infinite)
            }];
        let mut physics = Physics::new(Some(rom.to_path_buf()), world_tiles(&truth));
        assert!(physics.add(&mut vehicles[0]));
        let waves = recorded_waves(&truth);
        let mass = vehicles[0].definition.hull.as_ref().map_or(0.0, |h| h.mass);
        eprintln!("{head}: our hull {mass:.1} kg; layout {} bytes, {} state block(s)", layout.block.len(), states.len());
        let last = states.last().unwrap().0 + 1 - first;
        let mut ours = sw_core::hash::HashMap::default();
        for tick in 1..=last {
            let wind = waves.iter().take_while(|(t, _)| i64::from(*t) - i64::from(first) + 1 <= i64::from(tick)).last().or(waves.first()).map_or([0.0; 3], |(_, w)| *w);
            physics.set_wind([wind[0] * 100.0, wind[1] * 100.0]);
            recorded_wind_for_parts(&mut physics, [wind[0], wind[1]]);
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            if states.iter().any(|(t, _)| *t + 1 - first == tick) {
                let logic = vehicles[0].logic.as_ref().unwrap();
                let d = logic.drive();
                ours.insert(
                    tick,
                    format!(
                        "y {:.1} torque {:.2?} motors (thr, rps) {:.2?} rotors (prop_vel, render, collective) {:.2?}",
                        vehicles[0].transform.pos[1],
                        d.net.islands.iter().map(|i| i.rps).collect::<Vec<_>>(),
                        d.motors.iter().map(|m| (m.state.throttle, m.state.rotations_per_second)).collect::<Vec<_>>(),
                        d.rotors.iter().map(|r| (r.state.prop_vel, r.state.render_rotation_vel, r.state.collective)).collect::<Vec<_>>()
                    ),
                );
            }
        }
        // Every field of the drive's parts and the networks' raw words, in
        // the last block, to see what is where.
        if let Some((tick, block)) = states.last() {
            let islands: Vec<String> = layout.islands.iter().map(|i| format!("{:?}@{}:{}", i.kind, i.at, block[i.at..i.at + i.len.min(16)].iter().map(|b| format!("{b:02x}")).collect::<String>())).collect();
            eprintln!("{head} t{tick} islands {}", islands.join(" "));
            for (p, part) in layout.components.iter().enumerate().filter(|(_, p)| matches!(p.class, 2 | 31)) {
                let fields: Vec<String> = layout.fields(p).filter(|(_, at, _)| *at + 4 <= block.len()).map(|(n, at, _)| format!("{n}@{at}={:.3}", f32_at(block, at))).collect();
                eprintln!("{head} t{tick} class {} at {}: {}", part.class, part.at, fields.join(","));
            }
        }
        for (tick, block) in &states {
            let torque: Vec<f32> = layout.islands.iter().filter(|i| i.kind == sw_core::state::Network::Torque).map(|i| f32_at(block, i.at)).collect();
            let field = |p: usize, name: &str| layout.field(p, name).map_or(f32::NAN, |(at, _)| f32_at(block, at));
            let motors: Vec<(f32, f32)> = (0..layout.components.len()).filter(|p| layout.components[*p].class == 31).map(|p| (field(p, "throttle"), field(p, "rotations_per_second"))).collect();
            let rotors: Vec<(f32, f32, f32)> = (0..layout.components.len()).filter(|p| layout.components[*p].class == 2).map(|p| (field(p, "prop_vel"), field(p, "render_rotation_vel"), field(p, "collective"))).collect();
            let at = truth.motion.iter().take_while(|(t, _)| t <= tick).last().map_or(f64::NAN, |(_, p)| p.at[1]);
            eprintln!("{head} {:.1}s original: y {at:.1} torque {torque:.2?} motors (thr, rps) {motors:.2?} rotors (prop_vel, render, collective) {rotors:.2?}", f64::from(*tick + 1 - first) / TICKS);
            eprintln!("{head} {:.1}s ours:     {}", f64::from(*tick + 1 - first) / TICKS, ours.get(&(*tick + 1 - first)).cloned().unwrap_or_default());
        }
    }
}

/// The aircraft of `SW_TRUTH` (`air_*`) under the one damping rule (each
/// body's own `D`: 0 out of the water for a body with a downward face and
/// cells, so 0.1 by the floor; 0.4 for one without; `read_aero.md` 1.2),
/// under rapier and under Bullet. Run alone (`groundtruth_air_rules`): it
/// sets fitting switches every test of the process sees. Prints.
#[test]
fn groundtruth_air_rules() {
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else { return };
    let mut files: Vec<std::path::PathBuf> = std::fs::read_dir(&folder).unwrap().flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "traj")).collect();
    files.sort();
    for file in &files {
        let Ok(truth) = parse(&std::fs::read_to_string(file).unwrap()) else { continue };
        if truth.kind != "air" {
            continue;
        }
        use sw_core::space::Backend;
        let runs = [(Backend::Rapier, true, true), (Backend::Bullet, true, true)];
        for (backend, faces, blades) in runs {
            sw_core::skin::FIT_AIR_FACES.store(faces, std::sync::atomic::Ordering::Relaxed);
            crate::physics::FIT_BLADE_BODIES.store(blades, std::sync::atomic::Ordering::Relaxed);
            let compared = sw_core::space::with_backend(backend, || compare(&truth, Path::new(&rom), Path::new(&folder), false, true));
            match compared {
                Ok(compared) => {
                    for line in compared.lines.iter().filter(|l| l.contains("left the ground") || l.contains("height/speed") || l.contains("rates deg/s") || l.contains("yaw rate") || l.contains("early")) {
                        let tag = format!("physics: [{backend:?} faces {faces} blades {blades}] ");
                        eprintln!("{}", line.replace(" with skin forces", "").replacen("physics: ", &tag, 1));
                    }
                }
                Err(e) => eprintln!("physics: {}: not compared: {e}", truth.name),
            }
        }
    }
    sw_core::skin::FIT_AIR_FACES.store(sw_core::skin::AIR_ON_FACES, std::sync::atomic::Ordering::Relaxed);
    crate::physics::FIT_BLADE_BODIES.store(true, std::sync::atomic::Ordering::Relaxed);
}

/// The plane of `SW_TRUTH` (`air_plane`) for its first four seconds: the
/// spin of its body and of its propeller's blades, in the body's axes,
/// and the propeller's speed. Prints.
#[test]
fn groundtruth_air_spin() {
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else { return };
    let (folder, rom) = (Path::new(&folder), Path::new(&rom));
    let mut files: Vec<std::path::PathBuf> = std::fs::read_dir(folder).unwrap().flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "traj")).collect();
    files.sort();
    for path in files {
        let Ok(truth) = parse(&std::fs::read_to_string(&path).unwrap()) else { continue };
        if truth.name != "air_plane" && truth.name != "air_quad" {
            continue;
        }
        let mut vehicles = vec![{
                let definition = vehicle_file(&truth.file, rom, folder).unwrap().remove(0);
                let infinite = ran_on_infinite_batteries(&truth, &definition);
                placed(definition, &truth.spawn, truth.vehicle, infinite)
            }];
        let mut physics = Physics::new(Some(rom.to_path_buf()), world_tiles(&truth));
        assert!(physics.add(&mut vehicles[0]));
        for tick in 1..=300u32 {
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            if tick % 6 == 0 && (tick <= 150 || tick % 30 == 0) {
                let rot = vehicles[0].transform.rot;
                let local = |w: [f64; 3]| {
                    let frame = sw_core::drive::BodyFrame::new([0.0; 3], rot, [0.0; 3], [0.0; 3], 0.0);
                    [0, 1, 2].map(|a| (sw_core::drive::dot(w.map(|v| v as f32), frame.axes[a]) * 100.0).round() / 100.0)
                };
                let spins: Vec<String> = physics.spins(truth.vehicle).iter().map(|(w, _)| format!("{:?}", local(*w))).collect();
                let d = vehicles[0].logic.as_ref().unwrap().drive();
                eprintln!(
                    "vehicle air spin {} {:.2}s y {:.2}: spins (body axes) {} rotors {:.2?}",
                    truth.name,
                    f64::from(tick) / TICKS,
                    vehicles[0].transform.pos[1],
                    spins.join(" "),
                    d.rotors.iter().map(|r| r.state.render_rotation_vel).collect::<Vec<_>>()
                );
            }
        }
    }
}

/// An aircraft of `SW_TRUTH` (`SW_TRACE_NAME`, `air_plane_elevator` when
/// not set) under Bullet, tick by tick from its second to its sixth: where
/// it is and how it moves, what its drive pushes with, each rotor's speed,
/// and what touches each of its bodies (pieces first, then the parts: the
/// blades) with the impulse of the last step. Prints.
#[test]
fn groundtruth_air_trace() {
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else { return };
    let wanted = std::env::var("SW_TRACE_NAME").unwrap_or_else(|_| "air_plane_elevator".to_owned());
    let (folder, rom) = (Path::new(&folder), Path::new(&rom));
    for path in truth_files(&folder.to_string_lossy()) {
        let Ok(truth) = parse(&std::fs::read_to_string(&path).unwrap()) else { continue };
        if !wanted.split(',').any(|w| w == truth.name) {
            continue;
        }
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, || {
            let mut vehicles = vec![{
                let definition = vehicle_file(&truth.file, rom, folder).unwrap().remove(0);
                let infinite = ran_on_infinite_batteries(&truth, &definition);
                placed(definition, &truth.spawn, truth.vehicle, infinite)
            }];
            let mut physics = Physics::new(Some(rom.to_path_buf()), world_tiles(&truth));
            assert!(physics.add(&mut vehicles[0]));
            let mut last = vehicles[0].transform.pos;
            let ticks = std::env::var("SW_TRACE_TICKS").ok().and_then(|v| v.parse().ok()).unwrap_or(360u32);
            for tick in 1..=ticks {
                physics.tick_logic(&mut vehicles, tick);
                let d = vehicles[0].logic.as_ref().unwrap().drive();
                let pushed = d.pushes().iter().fold([0.0f32; 3], |s, p| [s[0] + p.force[0], s[1] + p.force[1], s[2] + p.force[2]]);
                physics.step(&mut vehicles, tick);
                let pos = vehicles[0].transform.pos;
                let velocity = [0, 1, 2].map(|i| (pos[i] - last[i]) * 60.0);
                last = pos;
                let range = |name: &str, default: u32| std::env::var(name).ok().and_then(|v| v.parse().ok()).unwrap_or(default);
                if tick < range("SW_TRACE_FROM", 60) || tick > range("SW_TRACE_TO", 270) || tick % range("SW_TRACE_EVERY", 6) != 0 {
                    continue;
                }
                let rot = vehicles[0].transform.rot;
                let frame = sw_core::drive::BodyFrame::new([0.0; 3], rot, [0.0; 3], [0.0; 3], 0.0);
                let local = |w: [f64; 3]| [0, 1, 2].map(|a| (sw_core::drive::dot(w.map(|v| v as f32), frame.axes[a]) * 10.0).round() / 10.0);
                let mut by: std::collections::BTreeMap<(usize, bool), (usize, f64, f64)> = std::collections::BTreeMap::new();
                for (k, _, other, i, at) in physics.touching_pieces(truth.vehicle) {
                    let e = by.entry((k, other)).or_default();
                    e.0 += 1;
                    e.1 += (i[0] * i[0] + i[1] * i[1] + i[2] * i[2]).sqrt() * 60.0;
                    e.2 = e.2.min(at[1]);
                }
                let mut touches: Vec<String> = by.iter().map(|((k, other), (n, newtons, _))| format!("b{k}{} {n}x {:.1}kN", if *other { " on bodies" } else { "" }, newtons / 1000.0)).collect();
                // `SW_TRACE_POINTS=1`: where each contact is, world.
                if std::env::var("SW_TRACE_POINTS").is_ok() {
                    for (k, at, mine, theirs, ground, i, n) in physics.contact_points(truth.vehicle) {
                        touches.push(format!("b{k}c{mine}{}{theirs}@{:?}n{:?}:{:.2}kN", if ground { "-g" } else { "-B" }, at.map(|v| (v * 100.0).round() / 100.0), n.map(|v| (v * 100.0).round() / 100.0), i * 60.0 / 1000.0));
                    }
                }
                let spins = physics.spins(truth.vehicle);
                let base = spins.first().map_or([0.0; 3], |s| s.1);
                let parts: Vec<String> = spins.iter().skip(1).map(|(w, c)| format!("spin {:?} at {:?}", local(*w), local([c[0] - base[0], c[1] - base[1], c[2] - base[2]]))).collect();
                let d = vehicles[0].logic.as_ref().unwrap().drive();
                // The original's reference body about the same tick, and the
                // ground under ours.
                let first = truth.motion[0].0;
                let orig = truth.motion.iter().take_while(|(t, _)| *t <= first + tick - 1).last().map(|(_, p)| p.at.map(|v| (v * 10.0).round() / 10.0));
                let under = physics.ground_under(pos[0], pos[2], pos[1] + 60.0);
                eprintln!(
                    "vehicle trace {} {:.2}s at {:?} original {:?} ground {:?} asleep {:?} drive ticked {}",
                    truth.name,
                    f64::from(tick) / TICKS,
                    pos.map(|v| (v * 10.0).round() / 10.0),
                    orig,
                    under.map(|g| (g * 100.0).round() / 100.0),
                    physics.asleep(truth.vehicle),
                    d.ticked()
                );
                eprintln!(
                    "vehicle trace {} {:.2}s y {:.2} v {:?} (body {:?}) spin {:?}; pushed {:?} N (body {:?}); rotors (vel, render, inflow) {:?}; touching [{}]; parts [{}]",
                    truth.name,
                    f64::from(tick) / TICKS,
                    pos[1],
                    velocity.map(|v| (v * 10.0).round() / 10.0),
                    local(velocity),
                    spins.first().map(|s| local(s.0)),
                    pushed.map(|v| v.round()),
                    local(pushed.map(f64::from)),
                    d.rotors.iter().map(|r| ((r.state.prop_vel * 100.0).round() / 100.0, (r.state.render_rotation_vel * 100.0).round() / 100.0, (r.state.inflow * 10.0).round() / 10.0)).collect::<Vec<_>>(),
                    touches.join(", "),
                    parts.join(", ")
                );
            }
        });
        // The first recording of a name only.
        if wanted.split(',').count() == 1 {
            break;
        }
    }
}

/// An aircraft of `SW_TRACE_NAME` (`air_plane` when not set) under
/// Bullet, every third tick from `SW_TRACE_FROM` (40) to `SW_TRACE_TO`
/// (110): its velocity and spin, and every push its drive gave that tick
/// (thrust, each surface), in newtons per kilogram of the vehicle. Prints.
#[test]
fn groundtruth_air_pushes() {
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else { return };
    let wanted = std::env::var("SW_TRACE_NAME").unwrap_or_else(|_| "air_plane".to_owned());
    let range = |name: &str, default: u32| std::env::var(name).ok().and_then(|v| v.parse().ok()).unwrap_or(default);
    let (from, to) = (range("SW_TRACE_FROM", 40), range("SW_TRACE_TO", 110));
    let (folder, rom) = (Path::new(&folder), Path::new(&rom));
    for path in truth_files(&folder.to_string_lossy()) {
        let Ok(truth) = parse(&std::fs::read_to_string(&path).unwrap()) else { continue };
        if truth.name != wanted {
            continue;
        }
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, || {
            let mut vehicles = vec![{
                let definition = vehicle_file(&truth.file, rom, folder).unwrap().remove(0);
                let infinite = ran_on_infinite_batteries(&truth, &definition);
                placed(definition, &truth.spawn, truth.vehicle, infinite)
            }];
            let mut physics = Physics::new(Some(rom.to_path_buf()), truth.tiles.clone());
            assert!(physics.add(&mut vehicles[0]));
            let waves = recorded_waves(&truth);
            let mass = vehicles[0].definition.hull.as_ref().map_or(0.0, |h| h.mass);
            if let Some(h) = vehicles[0].definition.hull.as_ref() {
                eprintln!("vehicle pushes {} hull mass {:.1} centre {:.3?} bounds {:?} boxes {} slopes {}", truth.name, h.mass, h.centre, h.bounds, h.boxes.len(), h.regions.iter().filter(|r| r.points.is_some()).count());
            }
            let mut last = vehicles[0].transform.pos;
            for tick in 1..=to {
                let wind = waves.first().map_or([0.0; 3], |(_, w)| *w);
                physics.set_wind([wind[0] * 100.0, wind[1] * 100.0]);
            recorded_wind_for_parts(&mut physics, [wind[0], wind[1]]);
                physics.tick_logic(&mut vehicles, tick);
                let d = vehicles[0].logic.as_ref().unwrap().drive();
                // The pushes of more than 0.1 m/s2 each.
                let pushes: Vec<String> = d
                    .pushes()
                    .iter()
                    .filter(|p| p.force.iter().map(|f| f * f).sum::<f32>().sqrt() > 0.1 * mass as f32)
                    .map(|p| format!("{:.2?}@{:.1?}", p.force.map(|f| f / mass as f32), p.at.map(|a| a as f32)))
                    .collect();
                physics.step(&mut vehicles, tick);
                if tick == 2 {
                    eprintln!("vehicle pushes {} Bullet's (mass, inertia) of each body: {:.3?}", truth.name, physics.inertias(truth.vehicle));
                }
                let pos = vehicles[0].transform.pos;
                let velocity = [0, 1, 2].map(|i| ((pos[i] - last[i]) * 60.0 * 100.0).round() / 100.0);
                last = pos;
                if tick >= from && tick % 3 == 0 {
                    let spins = physics.spins(truth.vehicle);
                    eprintln!(
                        "vehicle pushes {} t{tick} mass {mass:.1} v {velocity:?} spin {:?} wind {:?}: {}",
                        truth.name,
                        spins.first().map(|s| s.0.map(|w| (w * 100.0).round() / 100.0)),
                        wind.map(|w| w * 100.0),
                        pushes.join(" ")
                    );
                }
            }
        });
        break;
    }
}

/// How fast a body turns about the world's up between two orientations
/// (x, y, z, w) `ticks` apart, rad/s: the up part of `q1 q0*`.
fn yaw_rate(q0: [f32; 4], q1: [f32; 4], ticks: f64) -> f64 {
    let [x0, y0, z0, w0] = q0.map(f64::from);
    let [x1, y1, z1, w1] = q1.map(f64::from);
    // q1 * conj(q0): its y and w.
    let (x0, y0, z0) = (-x0, -y0, -z0);
    let w = w1 * w0 - x1 * x0 - y1 * y0 - z1 * z0;
    let y = w1 * y0 + y1 * w0 + z1 * x0 - x1 * z0;
    let (y, w) = if w < 0.0 { (-y, -w) } else { (y, w) };
    2.0 * y.atan2(w) / (ticks / TICKS)
}

/// The rotorcraft of `SW_TRUTH` (`air_coaxial`, `air_tail_rotor`) under
/// Bullet over their first three seconds: every five ticks how fast the
/// airframe turns about the world's up against how fast the original's did
/// over the same five ticks (from its recorded orientations), the blades'
/// body's spin, the rotors' speeds and how high it is against the
/// original. Prints; for the sense and size of a rotor's couple
/// (`sw_core::flight::rotor::COUPLE_DIRECTION`).
#[test]
fn groundtruth_air_yaw() {
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else { return };
    let (folder, rom) = (Path::new(&folder), Path::new(&rom));
    let mut done = Vec::new();
    for path in truth_files(&folder.to_string_lossy()) {
        let Ok(truth) = parse(&std::fs::read_to_string(&path).unwrap()) else { continue };
        if !["air_coaxial", "air_tail_rotor"].contains(&truth.name.as_str()) || done.contains(&truth.name) {
            continue;
        }
        done.push(truth.name.clone());
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, || {
            let mut vehicles = vec![{
                let definition = vehicle_file(&truth.file, rom, folder).unwrap().remove(0);
                let infinite = ran_on_infinite_batteries(&truth, &definition);
                placed(definition, &truth.spawn, truth.vehicle, infinite)
            }];
            let mut physics = Physics::new(Some(rom.to_path_buf()), world_tiles(&truth));
            assert!(physics.add(&mut vehicles[0]));
            let first = truth.motion[0].0;
            let mut ours_before = vehicles[0].transform.rot;
            for tick in 1..=180u32 {
                physics.tick_logic(&mut vehicles, tick);
                physics.step(&mut vehicles, tick);
                if tick % 5 != 0 {
                    continue;
                }
                let rot = vehicles[0].transform.rot;
                let ours = yaw_rate(ours_before, rot, 5.0);
                ours_before = rot;
                let at = |t: u32| truth.motion.iter().take_while(|(m, _)| *m <= t).last().map(|(_, p)| *p);
                let original = match (at(first + tick - 6), at(first + tick - 1)) {
                    (Some(a), Some(b)) => Some((yaw_rate(a.rot, b.rot, 5.0), b.at[1])),
                    _ => None,
                };
                let spins = physics.spins(truth.vehicle);
                let d = vehicles[0].logic.as_ref().unwrap().drive();
                eprintln!(
                    "vehicle yaw {} {:.2}s: ours {:+.2} rad/s (frame y {:+.2}, blades y {:?}) y {:.2}; original {:?}; rotors (vel, pitch) {:?}",
                    truth.name,
                    f64::from(tick) / TICKS,
                    ours,
                    spins.first().map_or(f64::NAN, |s| s.0[1]),
                    spins.iter().skip(1).map(|s| (s.0[1] * 10.0).round() / 10.0).collect::<Vec<_>>(),
                    vehicles[0].transform.pos[1],
                    original.map(|(r, y)| ((r * 100.0).round() / 100.0, (y * 100.0).round() / 100.0)),
                    d.rotors.iter().map(|r| ((r.state.prop_vel * 100.0).round() / 100.0, (r.state.pitch() * 100.0).round() / 100.0)).collect::<Vec<_>>(),
                );
            }
        });
    }
}

/// The `.traj` files of `SW_TRUTH`, sorted.
fn truth_files(folder: &str) -> Vec<std::path::PathBuf> {
    let mut files: Vec<std::path::PathBuf> = std::fs::read_dir(folder)
        .unwrap_or_else(|e| panic!("{folder}: {e}"))
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|e| e == "traj"))
        .collect();
    files.sort();
    files
}

/// Every scenario of `SW_TRUTH` run under each of `runs` (a label, the
/// library, Bullet's rate, whether joined bodies collide under Bullet) and
/// held against the original's: the lines of [`compare`] with the label
/// after `physics: `, and what each run took.
fn under_backends(runs: &[(&str, sw_core::space::Backend, u32, bool, bool)]) {
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else {
        eprintln!("SW_TRUTH and SW_GAME_ROM are not both set: nothing compared");
        return;
    };
    for file in &truth_files(&folder) {
        let name = file.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
        let truth = match parse(&std::fs::read_to_string(file).unwrap()) {
            Ok(truth) => truth,
            Err(e) => {
                eprintln!("physics: {name}: not read: {e}");
                continue;
            }
        };
        // `SW_BACKENDS=bullet,rapier`: only the runs of those labels.
        let only = std::env::var("SW_BACKENDS").ok();
        for (label, backend, rate, collide, oriented) in runs {
            if only.as_deref().is_some_and(|o| !o.split(',').any(|l| l == *label)) {
                continue;
            }
            let started = std::time::Instant::now();
            let compared = sw_core::space::with_backend(*backend, || {
                sw_core::space::with_bullet_settings(*rate, *collide, *oriented, || compare(&truth, Path::new(&rom), Path::new(&folder), false, sw_core::space::SKIN_FORCES))
            });
            match compared {
                Ok(compared) => {
                    for line in &compared.lines {
                        eprintln!("{}", line.replacen("physics: ", &format!("physics: [{label}] "), 1));
                    }
                }
                Err(e) => eprintln!("physics: [{label}] {name}: not compared: {e}"),
            }
            eprintln!("physics: [{label}] groundtruth {} took {} ms", truth.name, started.elapsed().as_millis());
        }
    }
}

/// The scenarios of `SW_TRUTH` (with `SW_GAME_ROM`) under rapier and under
/// the original's Bullet 2.87 at 180 Hz, joined bodies colliding as in the
/// original. Prints.
#[test]
fn both_backends_against_the_originals_recordings() {
    use sw_core::space::Backend;
    under_backends(&[("rapier", Backend::Rapier, 180, true, true), ("bullet", Backend::Bullet, 180, true, true)]);
}

/// The same under Bullet alone, at 180 Hz.
#[test]
fn bullet_against_the_originals_recordings() {
    use sw_core::space::Backend;
    under_backends(&[("bullet", Backend::Bullet, 180, true, true)]);
}

/// The same under Bullet at the original's two other rates.
#[test]
fn bullet_rates_against_the_originals_recordings() {
    use sw_core::space::Backend;
    under_backends(&[("bullet60", Backend::Bullet, 60, true, true), ("bullet120", Backend::Bullet, 120, true, true)]);
}

/// The same under Bullet with the bodies of a joint kept apart (as rapier
/// has them).
#[test]
fn bullet_joined_apart_against_the_originals_recordings() {
    use sw_core::space::Backend;
    under_backends(&[("bullet-apart", Backend::Bullet, 180, false, true)]);
}

/// The same under Bullet with plain two-sided ground triangles, without
/// the game's contact callback
/// ([`sw_core::space::backend::BULLET_ORIENTED_GROUND`]).
#[test]
fn bullet_plain_ground_against_the_originals_recordings() {
    use sw_core::space::Backend;
    under_backends(&[("bullet-plain", Backend::Bullet, 180, true, false)]);
}

/// What a tick of the physics costs under each library, for the vehicles of
/// `SW_TRUTH` put where the recording put them and left alone for 600
/// ticks: the whole step, the part of it after the water (the pushes, the
/// library's step and, under Bullet, the copying to and from it), and
/// Bullet's own `stepSimulation`. Prints.
#[test]
fn cost_of_a_tick_under_both_backends() {
    use sw_core::space::{with_backend, Backend};
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else {
        eprintln!("SW_TRUTH and SW_GAME_ROM are not both set: nothing timed");
        return;
    };
    let ticks = 600u32;
    for file in &truth_files(&folder) {
        let Ok(truth) = parse(&std::fs::read_to_string(file).unwrap()) else { continue };
        for backend in [Backend::Rapier, Backend::Bullet] {
            let timed = with_backend(backend, || -> Result<String, String> {
                let mut physics = Physics::new(Some(Path::new(&rom).to_path_buf()), world_tiles(&truth));
                // The vehicles the document is cut into, all of them.
                let mut vehicles: Vec<Vehicle> = vehicle_file(&truth.file, Path::new(&rom), Path::new(&folder))?
                    .into_iter()
                    .enumerate()
                    .map(|(n, d)| placed(d, &truth.spawn, truth.vehicle + n as u32, truth.infinite_batteries))
                    .collect();
                if !physics.add(&mut vehicles[0]) {
                    return Err("not taken".into());
                }
                for vehicle in &mut vehicles[1..] {
                    physics.add(vehicle);
                }
                let bodies = vehicles[0].definition.assembly.as_ref().map_or(1, |a| a.pieces.len());
                let (mut whole, mut rest, mut awake_ticks) = (std::time::Duration::ZERO, std::time::Duration::ZERO, 0u32);
                for tick in 1..=ticks {
                    physics.tick_logic(&mut vehicles, tick);
                    let started = std::time::Instant::now();
                    physics.step(&mut vehicles, tick);
                    let took = started.elapsed();
                    if tick > 60 {
                        whole += took;
                        rest += physics.spent()[1];
                        awake_ticks += 1;
                    }
                }
                let per = |d: std::time::Duration| d.as_secs_f64() * 1e6 / f64::from(awake_ticks.max(1));
                Ok(format!("{bodies} bodies: step {:.0} us a tick, of it after the water {:.0} us", per(whole), per(rest)))
            });
            match timed {
                Ok(line) => eprintln!("physics: [{}] cost {}: {line}", if backend == Backend::Bullet { "bullet" } else { "rapier" }, truth.name),
                Err(e) => eprintln!("physics: cost {}: {e}", truth.name),
            }
        }
    }
}
