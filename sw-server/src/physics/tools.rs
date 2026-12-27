//! The tools' pass over the world (`sub_1405E7B70`, its first part;
//! `reference/notes/misc_classes.md`, class 58): once a tick, after the
//! vehicles' ticks, each tool's record (made by its tick `sub_14035F210`)
//! is looked at. A component an interact tool holds pressed is let go when
//! it has moved away from the start of the tool's ray; a tool whose active
//! byte changed looks along its ray (`sub_1405E8EB0`) for the nearest
//! component of any vehicle, and an interact tool that became active
//! presses it - a request 10 `use_vehicle_button` from the server's own
//! peer, as a hand's press - and lets it go when it stops.
//!
//! A welder (type 0) whose active byte changed sends request 9
//! `repair_vehicle` for what its ray meets (amount 2); an interact tool
//! that meets what takes no press toggles a door moved by hand (request 86
//! `set_manual_door`, the server's copy toggled at once) or lets a rope
//! hook's rope go (request 111 `snap_rope`). These requests go through the
//! server's own peer as the presses do; the session handles them as a
//! player's and passes them on ([`Physics::take_own_requests`]).
//!
//! Not ported: the meshes and surfaces of the ray's test (every voxel that
//! holds a component meets it), and the world's objects the ray can meet
//! (`sub_1400F4BF0`).

use sw_core::logic::misc::{ToolHeld, ToolRecord};

use super::Physics;
use crate::vehicle::{rotate, Vehicle};

/// Further than this (squared, metres) from the start of the tool's ray
/// the component it holds is let go (0x1405E7E50: 0.6625000238418579).
const LET_GO: f64 = 0.662_500_023_841_857_9;
/// The ray meets nothing farther than 0.75 m (squared, 0x1405E9A22).
const REACH: f32 = 0.5625;

/// The welder and the interact tool.
const WELDER: u32 = 0;
const INTERACT: u32 = 1;

/// What a welder mends a time (`+64 = 2`, 0x1405E8162).
const WELD_AMOUNT: i32 = 2;

/// A request a tool sent through the server's own peer, other than a
/// press: its type and body, and the passes left.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct OwnRequest {
    pub type_id: u32,
    pub body: Vec<u8>,
    wait: u32,
}

fn words(parts: &[&[u8]]) -> Vec<u8> {
    parts.concat()
}

/// Request 9 `repair_vehicle` (48 bytes): vehicle, body, voxel, the point
/// met (three `f64`), amount (0x1405E80F0..0x1405E8162).
fn repair_request(vehicle: u32, body: u32, voxel: [i32; 3], point: [f64; 3]) -> Vec<u8> {
    let v: Vec<u8> = voxel.iter().flat_map(|c| c.to_le_bytes()).collect();
    let p: Vec<u8> = point.iter().flat_map(|c| c.to_le_bytes()).collect();
    words(&[&vehicle.to_le_bytes(), &body.to_le_bytes(), &v, &p, &WELD_AMOUNT.to_le_bytes()])
}

/// Request 86 `set_manual_door` (22 bytes): vehicle, body, voxel, open,
/// sliding (0x1405E81E0..).
fn door_request(vehicle: u32, body: u32, voxel: [i32; 3], open: bool, sliding: bool) -> Vec<u8> {
    let v: Vec<u8> = voxel.iter().flat_map(|c| c.to_le_bytes()).collect();
    words(&[&vehicle.to_le_bytes(), &body.to_le_bytes(), &v, &[u8::from(open), u8::from(sliding)]])
}

/// Request 111 `snap_rope` (21 bytes): vehicle, body, voxel, 1.
fn rope_request(vehicle: u32, body: u32, voxel: [i32; 3]) -> Vec<u8> {
    let v: Vec<u8> = voxel.iter().flat_map(|c| c.to_le_bytes()).collect();
    words(&[&vehicle.to_le_bytes(), &body.to_le_bytes(), &v, &[1]])
}

/// Request 10 `use_vehicle_button` (34 bytes and the name): vehicle,
/// body, voxel, pressed (`+36`), the point (`+40`), let go of everything
/// (`+52`), the component's name (`+56`, `vt+680`), as `sub_1405E7B70`
/// fills it (0x1405E7F6C, 0x1405E81C1, 0x1405E83E9).
fn press_request(p: &Press) -> Vec<u8> {
    let v: Vec<u8> = p.voxel.iter().flat_map(|c| c.to_le_bytes()).collect();
    let point: Vec<u8> = p.point.iter().flat_map(|c| c.to_le_bytes()).collect();
    let length = u16::try_from(p.name.len()).unwrap_or(u16::MAX);
    words(&[
        &p.vehicle.to_le_bytes(),
        &p.body.to_le_bytes(),
        &v,
        &[u8::from(p.pressed)],
        &point,
        &[u8::from(p.release_all)],
        &length.to_le_bytes(),
        &p.name[..usize::from(length)],
    ])
}

/// A request 10 a tool sent: the vehicle's id, the body, the component's
/// `vp`, the point, pressed or let go, whether everything is let go, the
/// component's name, and the passes left before the server's peer hands
/// it on.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Press {
    vehicle: u32,
    body: u32,
    voxel: [i32; 3],
    point: [f32; 3],
    pressed: bool,
    release_all: bool,
    name: Vec<u8>,
    wait: u32,
}

/// The name a component gives a press (`vt+680` -> `sub_14023D580`): its
/// custom name. One without has its definition's localized name
/// (`sub_140231470`, "def_<file>_name" through the language table), which
/// is not read here: empty [I].
fn name_at(vehicles: &[Vehicle], vehicle: u32, body: u32, voxel: [i32; 3]) -> Vec<u8> {
    let Some(v) = vehicles.iter().find(|x| x.id == vehicle) else { return Vec::new() };
    v.definition
        .component_plans
        .get(body as usize)
        .and_then(|plans| plans.iter().find(|c| c.position == voxel))
        .and_then(|c| c.custom_name.as_deref())
        .map(|n| n.as_bytes().to_vec())
        .unwrap_or_default()
}

/// The passes a request waits in the server's own peer before it is
/// handled: the pass queues it on the peer's outgoing queue
/// (`sub_1401686F0(a4 + 832, ..)`), the next game tick hands it to the
/// request handler, so the button takes the press in the tick after next.
/// Checked against recordings of two vehicles: with 1 every
/// servo counter the tools' presses drive equals the original's at every
/// recorded block (with 0 they are 600 off at the first) [C].
const PEER_PASSES: u32 = 1;

/// Hands a request on to the vehicle it names (event 26, `sub_1405F48C0`).
fn apply(vehicles: &mut [Vehicle], p: &Press) {
    if let Some(logic) = vehicles.iter_mut().find(|x| x.id == p.vehicle).and_then(|x| x.logic.as_mut()) {
        logic.press_on(p.body, p.voxel, p.point, p.pressed, p.release_all);
    }
}

/// What the ray meets: the vehicle, the body, the component's `vp`, how
/// far (squared, metres) and where in the component (metres from its
/// origin, in its body's axes).
struct Met {
    vehicle: usize,
    body: u32,
    voxel: [i32; 3],
    distance: f32,
    point: [f32; 3],
    /// Where in the world (`v159` of `sub_1405E8EB0`).
    world: [f64; 3],
}

impl Physics {
    /// A point of a body's grid (metres) in the world, as its piece is.
    fn grid_to_world(&self, vehicle_id: u32, body: u32, grid: [f64; 3]) -> Option<[f64; 3]> {
        let at = self.bodies.iter().position(|b| b.vehicle == vehicle_id)?;
        let b = &self.bodies[at];
        let piece = b.pieces.get(*b.piece_of.get(body as usize)?)?;
        let frame = self.space.frame(piece.id)?;
        let r = rotate(frame.rotation, [0, 1, 2].map(|i| grid[i] - piece.centre[i]));
        Some([0, 1, 2].map(|i| frame.centre[i] + r[i]))
    }

    /// The requests other than presses that the tools' passes made and
    /// that the server's own peer now hands on.
    pub(crate) fn take_own_requests(&mut self) -> Vec<OwnRequest> {
        std::mem::take(&mut self.own_due)
    }

    /// The pass. Applies the presses to the vehicles' logic: the request
    /// the original sends itself is applied before the next tick.
    pub(super) fn tool_pass(&mut self, vehicles: &mut [Vehicle]) {
        let mut queued = std::mem::take(&mut self.own_requests);
        queued.retain_mut(|r| {
            if r.wait == 0 {
                self.own_due.push(r.clone());
                false
            } else {
                r.wait -= 1;
                true
            }
        });
        self.own_requests = queued;
        let mut requests: Vec<OwnRequest> = Vec::new();
        // What waited in the peer.
        let mut waiting = std::mem::take(&mut self.tool_presses);
        waiting.retain_mut(|p| {
            if p.wait == 0 {
                apply(vehicles, p);
                false
            } else {
                p.wait -= 1;
                true
            }
        });
        self.tool_presses = waiting;
        let wait = PEER_PASSES;
        let mut sent: Vec<Press> = Vec::new();
        let mut records: Vec<(usize, ToolRecord)> = Vec::new();
        for (v, vehicle) in vehicles.iter().enumerate() {
            if let Some(logic) = vehicle.logic.as_ref() {
                records.extend(logic.tools().into_iter().map(|r| (v, r)));
            }
        }
        if records.is_empty() {
            return;
        }
        let ray = |physics: &Physics, id: u32, r: &ToolRecord| -> Option<([f64; 3], [f64; 3])> {
            let s = physics.grid_to_world(id, r.body, r.start.map(f64::from))?;
            let e = physics.grid_to_world(id, r.body, r.end.map(f64::from))?;
            Some((s, e))
        };
        // First: what moved away from a tool is let go (0x1405E7DE0..
        // 0x1405E801C), the press's point as it was.
        for (v, r) in records.iter_mut() {
            let Some(held) = r.held else { continue };
            if !vehicles.iter().any(|x| x.id == held.vehicle) {
                continue;
            }
            let near = (|| {
                let (start, _) = ray(self, vehicles[*v].id, r)?;
                let centre = self.grid_to_world(held.vehicle, held.body, held.voxel.map(|c| f64::from(c as f32 * 0.25)))?;
                let d = [0, 1, 2].map(|i| start[i] - centre[i]);
                Some(d[0] * d[0] + d[1] * d[1] + d[2] * d[2] <= LET_GO)
            })();
            if near != Some(true) {
                // Pressed 0 and "let go of everything" 1 (0x1405E7F2B,
                // `v43[52] = 1`): no `onButtonPress`, and the button takes
                // it as a release of all (`vt+1104`).
                let name = name_at(vehicles, held.vehicle, held.body, held.voxel);
                sent.push(Press { vehicle: held.vehicle, body: held.body, voxel: held.voxel, point: held.point, pressed: false, release_all: true, name, wait });
                r.held = None;
                if let Some(logic) = vehicles[*v].logic.as_mut() {
                    logic.set_tool(r.index, r.seen, None);
                }
            }
        }
        // Then each record whose active byte changed (0x1405E8040..).
        for (v, r) in records.iter_mut() {
            if r.active == r.seen {
                continue;
            }
            let met = ray(self, vehicles[*v].id, r).and_then(|(start, end)| self.tool_ray(vehicles, *v, r, start, end));
            let mut held = r.held;
            match (met, r.tool_type) {
                // The welder, on or off alike (0x1405E80C2).
                (Some(met), WELDER) => {
                    let id = vehicles[met.vehicle].id;
                    requests.push(OwnRequest { type_id: 9, body: repair_request(id, met.body, met.voxel, met.world), wait });
                }
                (Some(met), INTERACT) if r.active => {
                    let id = vehicles[met.vehicle].id;
                    let target = vehicles[met.vehicle].logic.as_ref().and_then(|l| l.tool_target(met.body, met.voxel));
                    if let Some(press) = target {
                        held = Some(ToolHeld { vehicle: id, body: met.body, voxel: met.voxel, point: met.point });
                        if press {
                            let name = name_at(vehicles, id, met.body, met.voxel);
                            sent.push(Press { vehicle: id, body: met.body, voxel: met.voxel, point: met.point, pressed: true, release_all: false, name, wait });
                        }
                    } else if let Some(logic) = vehicles[met.vehicle].logic.as_mut() {
                        // What takes no press (0x1405E81A0..0x1405E82E9): a
                        // door moved by hand, unlocked or open, is toggled
                        // on the server's copy at once and request 86 sent;
                        // a rope hook gets request 111.
                        if let Some((open, locked, sliding)) = logic.manual_door(met.body, met.voxel) {
                            if !locked || open {
                                logic.set_manual_door(met.body, met.voxel, !open);
                                requests.push(OwnRequest { type_id: 86, body: door_request(id, met.body, met.voxel, !open, sliding), wait });
                            }
                        } else if logic.rope_hook_at(met.body, met.voxel).is_some() {
                            requests.push(OwnRequest { type_id: 111, body: rope_request(id, met.body, met.voxel), wait });
                        }
                    }
                }
                // Switched off (0x1405E8187 -> 0x1405E8340): only when the
                // ray meets something now, the held component is let go -
                // its voxel, point and name, but the vehicle and body of
                // what the ray meets (`v50+376`, `v166`), as the original
                // fills it. Meeting nothing, it stays held until it moves
                // away.
                (Some(met), INTERACT) if !r.active => {
                    if let Some(h) = held.take() {
                        let name = name_at(vehicles, h.vehicle, h.body, h.voxel);
                        let vehicle = vehicles[met.vehicle].id;
                        sent.push(Press { vehicle, body: met.body, voxel: h.voxel, point: h.point, pressed: false, release_all: false, name, wait });
                    }
                }
                _ => {}
            }
            r.seen = r.active;
            r.held = held;
            if let Some(logic) = vehicles[*v].logic.as_mut() {
                logic.set_tool(r.index, r.seen, held);
            }
        }
        for p in sent {
            // The request itself goes through the server's own peer as
            // well: the session passes it on to every client as event 26
            // (and calls `onButtonPress`), as the original's request
            // handler does for it (case 0xA, `relay_events.md` 10); the
            // clients press their own copies by it. The server's copy is
            // pressed here, at the same pass.
            requests.push(OwnRequest { type_id: 10, body: press_request(&p), wait: p.wait });
            if p.wait == 0 {
                apply(vehicles, &p);
            } else {
                self.tool_presses.push(Press { wait: p.wait - 1, ..p });
            }
        }
        for r in requests {
            if r.wait == 0 {
                self.own_due.push(r);
            } else {
                self.own_requests.push(OwnRequest { wait: r.wait - 1, ..r });
            }
        }
    }

    /// The nearest component the ray of a tool meets (`sub_1405E8EB0`):
    /// in each vehicle, the first voxel along the ray that holds a
    /// component other than the tool itself, within 0.75 m; of them, the
    /// nearest, the first vehicle on a tie.
    fn tool_ray(&self, vehicles: &[Vehicle], own: usize, r: &ToolRecord, start: [f64; 3], end: [f64; 3]) -> Option<Met> {
        let mut best: Option<Met> = None;
        let mut nearest = f32::MAX;
        for (w, vehicle) in vehicles.iter().enumerate() {
            let Some(logic) = vehicle.logic.as_ref() else { continue };
            let Some(at) = self.bodies.iter().position(|b| b.vehicle == vehicle.id) else { continue };
            let body = &self.bodies[at];
            let mut first: Option<(f64, Met)> = None;
            for (b, &piece) in body.piece_of.iter().enumerate() {
                let Some(p) = body.pieces.get(piece) else { continue };
                let Some(frame) = self.space.frame(p.id) else { continue };
                let back = [-frame.rotation[0], -frame.rotation[1], -frame.rotation[2], frame.rotation[3]];
                let local = |x: [f64; 3]| {
                    let q = rotate(back, [0, 1, 2].map(|i| x[i] - frame.centre[i]));
                    [0, 1, 2].map(|i| q[i] + p.centre[i])
                };
                let (from, to) = (local(start), local(end));
                for (t, cell) in super::weapons::cells(from, to) {
                    let Some(c) = logic.damage().component_at(b as u32, cell) else { continue };
                    let Some(plan) = vehicle.definition.component_plans.get(b).and_then(|body| body.get(c as usize)) else { continue };
                    let voxel = plan.position;
                    if w == own && b as u32 == r.body && voxel == r.voxel {
                        continue;
                    }
                    if first.as_ref().is_some_and(|(u, _)| *u <= t) {
                        break;
                    }
                    let length = (0..3).map(|i| (to[i] - from[i]).powi(2)).sum::<f64>().sqrt();
                    let distance = ((t * length) * (t * length)) as f32;
                    let hit = [0, 1, 2].map(|i| from[i] + (to[i] - from[i]) * t);
                    let point = [0, 1, 2].map(|i| (hit[i] - f64::from(voxel[i] as f32 * 0.25)) as f32);
                    let world = [0, 1, 2].map(|i| start[i] + (end[i] - start[i]) * t);
                    first = Some((t, Met { vehicle: w, body: b as u32, voxel, distance, point, world }));
                    break;
                }
            }
            if let Some((_, met)) = first {
                if met.distance < nearest && met.distance < REACH {
                    nearest = met.distance;
                    best = Some(met);
                }
            }
        }
        best
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sw_proto::Transform;

    /// A vehicle of a tool at (0, 0, 0) looking up and `ahead` at (0, 3, 0),
    /// on blocks, put in the world high above anything; the tool switched
    /// on for `ticks`. Returns the vehicle and the requests the server's
    /// own peer handed on.
    fn run(tool: &str, ahead: &str, ticks: u32) -> Option<(Vehicle, Vec<OwnRequest>)> {
        run_for(tool, ahead, ticks, ticks).map(|(v, r)| (v, r.into_iter().map(|(_, r)| r).collect()))
    }

    /// The same, the tool on for the first `on` ticks of `ticks`; each
    /// request with the tick it was handed on.
    fn run_for(tool: &str, ahead: &str, on: u32, ticks: u32) -> Option<(Vehicle, Vec<(u32, OwnRequest)>)> {
        let rom = std::env::var("SW_GAME_ROM").ok()?;
        let up = "r=\"1,0,0,0,1,0,0,0,1\"";
        let text = format!(
            "<vehicle><bodies><body unique_id=\"7\"><components>\
             <c><o {up}><vp x=\"1\"/></o></c><c><o {up}><vp x=\"-1\"/></o></c>\
             <c d=\"{tool}\"><o {up}/></c><c d=\"{ahead}\"><o {up}><vp y=\"3\"/></o></c>\
             </components></body></bodies></vehicle>"
        );
        let mut catalog = sw_core::definition::Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let mut definition = crate::vehicle::Definition::parse(&text, Some(&mut catalog)).unwrap();
        let logic = definition.logic.take();
        let mut vehicles = vec![Vehicle { transform: Transform { pos: [0.0, 200.0, 0.0], ..Transform::default() }, definition, logic, ..crate::vehicle::tests::small(3) }];
        let mut physics = Physics::new(None, Vec::new());
        vehicles[0].logic.as_mut().unwrap().set_infinite_batteries(true);
        assert!(physics.add(&mut vehicles[0]));
        let input = {
            let logic = vehicles[0].logic.as_ref().unwrap();
            let index = logic.tools()[0].index;
            logic.misc().list[index as usize].places[0]
        };
        let mut requests = Vec::new();
        for tick in 1..=ticks {
            vehicles[0].logic.as_mut().unwrap().values_mut().0[input as usize] = tick <= on;
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            requests.extend(physics.take_own_requests().into_iter().map(|r| (tick, r)));
        }
        Some((vehicles.remove(0), requests))
    }

    /// The welder: switched on, it sends request 9 for the block in front
    /// of it, with 2 to mend.
    #[test]
    fn a_welder_asks_to_repair_what_is_in_front_of_it() {
        let Some((_, requests)) = run("vehicle_tool_welder", "01_block", 10) else { return };
        let r = requests.first().expect("a request 9");
        assert_eq!(r.type_id, 9);
        assert_eq!(r.body.len(), 48);
        let head: Vec<u8> = [3u32, 0, 0, 3, 0].iter().flat_map(|w| w.to_le_bytes()).collect();
        assert_eq!(&r.body[..20], &head[..]);
        assert_eq!(i32::from_le_bytes(r.body[44..48].try_into().unwrap()), WELD_AMOUNT);
    }

    /// An interact tool in front of a push button presses it while on and
    /// lets it go when off; each press also goes out as request 10 from
    /// the server's own peer, which the session passes on to the clients
    /// as event 26 (they press their copies by it), handed on in the pass
    /// the server's copy takes it.
    #[test]
    fn an_interact_tools_presses_go_to_the_clients() {
        let Some((vehicle, requests)) = run_for("vehicle_tool_interact", "button_push", 20, 40) else { return };
        let presses: Vec<&(u32, OwnRequest)> = requests.iter().filter(|(_, r)| r.type_id == 10).collect();
        assert_eq!(presses.len(), 2, "{requests:?}");
        let head: Vec<u8> = [3u32, 0, 0, 3, 0].iter().flat_map(|w| w.to_le_bytes()).collect();
        for (n, (_, r)) in presses.iter().enumerate() {
            assert_eq!(&r.body[..20], &head[..]);
            assert_eq!(r.body[20], u8::from(n == 0), "pressed, then let go");
            assert_eq!(r.body[33], 0, "not a release of all");
            assert_eq!(&r.body[34..], &[0, 0], "no custom name");
            // As a player's: 36 bytes of event 26 from peer 0.
            let (item, _) = crate::relay::event(10, 0, None, &r.body).unwrap();
            assert_eq!((item.type_id, item.body.len()), (26, 36));
        }
        assert!(presses[1].0 > 20, "let go after the tool is off");
        let logic = vehicle.logic.as_ref().unwrap();
        assert!(!logic.parts().iter().any(|p| matches!(p.kind, sw_core::logic::Kind::Button(b) if b.input_from_world)), "let go on the server's copy");
    }

    /// The press is applied to the server's copy in the same pass it is
    /// handed on to the clients.
    #[test]
    fn the_server_and_the_clients_take_a_tools_press_together() {
        let rom = std::env::var("SW_GAME_ROM").ok();
        let Some(_) = rom else { return };
        let mut pressed_at = None;
        let mut told_at = None;
        for ticks in 1..12 {
            let Some((vehicle, requests)) = run_for("vehicle_tool_interact", "button_push", 12, ticks) else { return };
            let logic = vehicle.logic.as_ref().unwrap();
            if pressed_at.is_none() && logic.parts().iter().any(|p| matches!(p.kind, sw_core::logic::Kind::Button(b) if b.input_from_world)) {
                pressed_at = Some(ticks);
            }
            if told_at.is_none() && requests.iter().any(|(_, r)| r.type_id == 10) {
                told_at = Some(ticks);
            }
        }
        assert!(pressed_at.is_some());
        assert_eq!(pressed_at, told_at);
    }

    /// An interact tool in front of a door moved by hand toggles it: the
    /// server's copy at once, and request 86 (open, sliding) goes out.
    #[test]
    fn an_interact_tool_opens_a_door_moved_by_hand() {
        let Some((vehicle, requests)) = run("vehicle_tool_interact", "door_manual_sliding_small", 10) else { return };
        let r = requests.iter().find(|r| r.type_id == 86).expect("a request 86");
        assert_eq!(r.body.len(), 22);
        assert_eq!((r.body[20], r.body[21]), (1, 1), "open, sliding");
        assert_eq!(vehicle.logic.as_ref().unwrap().manual_door(0, [0, 3, 0]).map(|d| d.0), Some(true));
    }
}
