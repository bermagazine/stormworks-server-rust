//! Checks the codec against a recording of the original server.
//!
//! A recording names the player it was made with, so none is kept in the
//! repository. To run this, point `SW_CAPTURE` at a file written by
//! `tools/capture_original.py` (or its stripped form):
//!
//! ```text
//! SW_CAPTURE=/path/to/client-....jsonl cargo test -p sw-proto --test capture -- --nocapture
//! ```
//!
//! Without the variable the test passes without checking anything.

use std::collections::BTreeMap;

use sw_proto::world::{BodyState, VehiclePhysics};
use sw_proto::{Event, Message, Object, Pool, Reader, Stop};

/// The value of a string field in one line of the capture.
fn field<'a>(line: &'a str, key: &str) -> Option<&'a str> {
    let marker = format!("\"{key}\": \"");
    let start = line.find(&marker)? + marker.len();
    let end = line[start..].find('"')?;
    Some(&line[start..start + end])
}

/// The value of a number field in one line of the capture, as written.
fn field_raw<'a>(line: &'a str, key: &str) -> Option<&'a str> {
    let marker = format!("\"{key}\": ");
    let start = line.find(&marker)? + marker.len();
    let end = line[start..].find([',', '}'])?;
    Some(&line[start..start + end])
}

fn unhex(s: &str) -> Vec<u8> {
    (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
}

/// Type of the first event the decoder could not split, for a packet whose
/// pool was left undecoded.
fn first_unknown_type(pool: &Pool) -> Option<u32> {
    let Pool::Undecoded { count, tail } = pool else { return None };
    let mut r = Reader::new(tail);
    for _ in 0..*count {
        let type_id = r.u32()?;
        if Event::decode_body(type_id, &mut r).is_none() {
            return Some(type_id);
        }
    }
    None
}

/// The other direction: what a real game client sent, as written by
/// `sw-server --record`. Point `SW_CLIENT_CAPTURE` at such a file. With
/// `SW_DUMP_DIR` naming a directory, every vehicle a client asked to spawn
/// from a workbench is written there as it came, unpacked
/// (`spawn-<n>.bin`), for working on the format.
#[test]
fn recorded_client_packets_survive_a_round_trip() {
    let Ok(path) = std::env::var("SW_CLIENT_CAPTURE") else {
        eprintln!("SW_CLIENT_CAPTURE is not set: nothing checked");
        return;
    };
    let dump = std::env::var("SW_DUMP_DIR").ok();
    let print: Option<Vec<u32>> = std::env::var("SW_PRINT_REQUESTS").ok().map(|s| s.split(',').filter_map(|t| t.trim().parse().ok()).collect());
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let (mut packets, mut exact, mut spawns) = (0, 0, 0);
    let mut seen: BTreeMap<&'static str, usize> = BTreeMap::new();
    let mut unknown: BTreeMap<u32, usize> = BTreeMap::new();
    for line in text.lines() {
        // Handshakes are noted without their content.
        let Some(hex) = field(line, "hex").filter(|h| !h.is_empty()) else { continue };
        let bytes = unhex(hex);
        packets += 1;
        let decoded = sw_proto::decode(&bytes);
        assert!(!decoded.truncated, "a recorded packet reads as cut short");
        let mut whole = decoded.stop == Stop::Complete;
        for m in &decoded.messages {
            if let Message::RequestSpawnVehicle(s) = m {
                spawns += 1;
                let vehicle = sw_proto::pack::unpack(&s.blob_90);
                eprintln!(
                    "spawn {spawns}: at {:?} rot {:?}; vehicle {} byte(s) packed, {:?} unpacked; second blob {} byte(s); \
                     {:?}; raw {:?}; bill {:?}; word {}; {:?}; dwords {:?}",
                    s.transform.pos,
                    s.transform.rot,
                    s.blob_90.len(),
                    vehicle.as_ref().map(Vec::len),
                    s.blob_a0.len(),
                    String::from_utf8_lossy(&s.str_b0),
                    s.raw_d0.chunks(8).map(|c| f64::from_le_bytes(c.try_into().unwrap())).collect::<Vec<_>>(),
                    s.entries_e8.iter().map(|e| format!("{}={}", String::from_utf8_lossy(&e.name), e.value)).collect::<Vec<_>>(),
                    s.word_100,
                    String::from_utf8_lossy(&s.str_c0),
                    s.dwords_104
                );
                // With 14 among `SW_PRINT_REQUESTS`: the spawn as a packet
                // of its own, for sending it again (capture_original.py
                // --replay).
                if print.as_ref().is_some_and(|p| p.contains(&14)) {
                    let one = sw_proto::encode(std::slice::from_ref(m)).expect("a spawn encodes");
                    let hex: String = one.iter().map(|b| format!("{b:02x}")).collect();
                    eprintln!("message 14 at t {} : {hex}", field_raw(line, "t").unwrap_or("?"));
                }
                if let (Some(dir), Some(vehicle)) = (&dump, vehicle) {
                    let file = std::path::Path::new(dir).join(format!("spawn-{spawns}.bin"));
                    std::fs::write(&file, vehicle).unwrap_or_else(|e| panic!("{}: {e}", file.display()));
                }
            }
            let Message::Request(r) = m else { continue };
            for item in &r.requests.items {
                *seen.entry(item.name()).or_default() += 1;
                // `SW_PRINT_REQUESTS=10,100`: those requests with the
                // recording's time, their bodies in hex.
                if let (Some(types), sw_proto::request::Request::Other { type_id, body }) = (&print, item) {
                    if types.contains(type_id) {
                        let hex: String = body.iter().map(|b| format!("{b:02x}")).collect();
                        eprintln!("request {type_id} at t {} : {hex}", field_raw(line, "t").unwrap_or("?"));
                    }
                }
            }
            if let Some(rest) = &r.requests.rest {
                *unknown.entry(rest.first_type().unwrap_or(0)).or_default() += 1;
                whole = false;
            }
        }
        if whole {
            assert!(decoded.is_clean(), "decoded to the end but with bytes left over");
            assert_eq!(sw_proto::encode(&decoded.messages).unwrap(), bytes, "re-encoded packet differs");
            exact += 1;
        }
    }
    eprintln!("{packets} packet(s) from clients, {exact} decoded and re-encoded to the same bytes");
    eprintln!("requests seen: {seen:?}");
    eprintln!("packets stopped at a request type that is not ported (type: packets): {unknown:?}");
    assert!(packets > 0, "no client packets in {path}");
}

/// Every packet the scenarios of `tools/capture_original.py` send to the
/// original (its first batch, with made-up ids), as the script builds them:
/// `tests/data/scenario_packets.jsonl`, which `tools/test_capture_original.py`
/// keeps equal to what the script makes. Each must decode to its end into
/// the requests it is meant to be, carry its fields where the original
/// reads them, and encode back to the same bytes.
#[test]
fn the_scenario_scripts_packets_decode() {
    let text = include_str!("data/scenario_packets.jsonl");
    let mut seen: BTreeMap<String, usize> = BTreeMap::new();
    let u32_at = |b: &[u8], at: usize| u32::from_le_bytes(b[at..at + 4].try_into().unwrap());
    let f64_at = |b: &[u8], at: usize| f64::from_le_bytes(b[at..at + 8].try_into().unwrap());
    for line in text.lines() {
        let what = field(line, "what").expect("what");
        let bytes = unhex(field(line, "hex").expect("hex"));
        let decoded = sw_proto::decode(&bytes);
        assert!(decoded.stop == Stop::Complete && decoded.is_clean(), "{what}: does not decode to its end");
        assert_eq!(sw_proto::encode(&decoded.messages).unwrap(), bytes, "{what}: re-encoded packet differs");
        let [Message::Request(r)] = &decoded.messages[..] else { panic!("{what}: not one request message") };
        assert!(r.requests.rest.is_none(), "{what}: a request type that is not known");
        let names: Vec<&str> = r.requests.items.iter().map(|i| i.name()).collect();
        match what {
            "ask" => assert!(names.iter().all(|n| ["get_vehicle_data", "get_vehicle_state"].contains(n)) && !names.is_empty(), "{names:?}"),
            "fast_travel" => {
                // Moved near a spawn: the 25 tiles around; away from a
                // vehicle: the 9.
                assert_eq!(names[0], "fast_travel");
                assert!(names[1..].iter().all(|n| *n == "update_tile_state") && [10, 26].contains(&names.len()), "{names:?}");
            }
            "detach_character_from_seat" => assert_eq!(names, ["set_input_buttons", "detach_character_from_seat"]),
            "weather" => assert!(
                names == ["set_weather_stepping", "set_weather_parameters"] || names == ["set_weather_parameters", "set_weather_stepping"],
                "{names:?}"
            ),
            _ => assert_eq!(names, [what]),
        }
        *seen.entry(what.to_owned()).or_default() += 1;
        for item in &r.requests.items {
            match item {
                sw_proto::Request::Other { type_id: 35, body } => {
                    // The matrix: axes of unit length, a place, then the file.
                    assert_eq!(f64_at(body, 120), 1.0);
                    assert!((f64_at(body, 0).powi(2) + f64_at(body, 16).powi(2) - 1.0).abs() < 1e-9);
                    let name = String::from_utf8_lossy(&body[130..]);
                    // A file of the game, or one beside the game folder.
                    assert!((name.starts_with("data/") || name.starts_with("../../sw-groundtruth")) && name.ends_with(".xml"), "{name}");
                }
                sw_proto::Request::Other { type_id: 42, body } => {
                    // Rain, fog, wind: 0 or 1 in the batches.
                    let v: Vec<f32> = body.chunks(4).map(|c| f32::from_le_bytes(c.try_into().unwrap())).collect();
                    assert!(v.len() == 3 && v.iter().all(|x| (0.0..=1.0).contains(x)), "{v:?}");
                }
                sw_proto::Request::Other { type_id: 44, body } => assert!(body.len() == 1 && body[0] <= 1),
                sw_proto::Request::Other { type_id: 34, body } => {
                    assert!((0..3).all(|i| f64_at(body, 8 * i).is_finite()) && body[24] == 0);
                }
                sw_proto::Request::Other { type_id: 12, body } => {
                    // Character, vehicle, body, then a voxel of the seat.
                    assert!(u32_at(body, 0) == 3136 && u32_at(body, 8) < 64);
                    assert!(u32_at(body, 4) >= 9);
                }
                sw_proto::Request::Other { type_id: 13, body } => assert_eq!(u32_at(body, 0), 3136),
                sw_proto::Request::Other { type_id: 10, body } => {
                    // Pressed or let go at 20; "let go of everything" at 33
                    // is not set; no name.
                    assert!(u32_at(body, 0) >= 9 && body[20] <= 1 && body[33] == 0 && body.len() == 36);
                }
                sw_proto::Request::Other { type_id: 100, body } => {
                    let word = u64::from_le_bytes(body[..8].try_into().unwrap());
                    // W A S D, trigger, pedals, throttle (bits 0-3, 10-14)
                    // and hotkeys 1-9 (bits 15-23).
                    let known: u64 = 0b1111 | (0b11111 << 10) | (0x1FF << 15);
                    assert!(word & !known == 0 && body[8..].iter().all(|b| *b == 0), "{word:#x}");
                }
                sw_proto::Request::SetAuthoritativeTransform { position, vec_28, .. } => {
                    assert!(position.iter().chain(vec_28).all(|v| v.is_finite()));
                }
                _ => {}
            }
        }
    }
    eprintln!("scenario packets: {seen:?}");
    for what in ["debug_spawn_vehicle", "fast_travel", "attach_character_to_seat", "use_vehicle_button", "set_input_buttons", "clear_all_vehicles", "weather"] {
        assert!(seen.contains_key(what), "no {what} among {seen:?}");
    }
}

/// A trajectory file (`tools/extract_trajectory.py`) against the recording it
/// was made from (`SW_CAPTURE`, its stripped form will do): every
/// `set_vehicle_body_motion_state` of the trajectory's vehicle that this
/// decoder can reach is in the file, with the same numbers. The script finds
/// the events by their shape; this says it found them right.
/// `SW_TRUTH_FILE` names the trajectory file, or `SW_TRUTH` a folder of them.
#[test]
fn trajectory_files_hold_what_the_recording_holds() {
    let Ok(path) = std::env::var("SW_CAPTURE") else { return };
    let files: Vec<std::path::PathBuf> = match (std::env::var("SW_TRUTH_FILE"), std::env::var("SW_TRUTH")) {
        (Ok(file), _) => vec![file.into()],
        (_, Ok(folder)) => std::fs::read_dir(folder).unwrap().flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "traj")).collect(),
        _ => return,
    };
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    // Every event 129 this decoder reaches: (vehicle, tick, words as the
    // trajectory writes them).
    let mut decoded: Vec<(u32, u32, Vec<f64>)> = Vec::new();
    for line in text.lines() {
        if field(line, "dir") != Some("s2c") {
            continue;
        }
        let bytes = unhex(field(line, "hex").expect("hex field"));
        for m in &sw_proto::decode_old(&bytes).messages {
            let Message::Update(u) = m else { continue };
            let Some(events) = u.events.events() else { continue };
            for e in events {
                if let Event::SetVehicleBodyMotionState { vehicle_id, due_tick, bodies } = e {
                    let mut words = vec![f64::from(due_tick), bodies.len() as f64];
                    for b in &bodies {
                        match b {
                            sw_proto::world::BodyMotion::Absolute { rotation, position } => {
                                words.push(1.0);
                                words.extend(rotation.iter().map(|v| f64::from(*v)));
                                words.extend(position);
                            }
                            sw_proto::world::BodyMotion::Relative { rotation, position } => {
                                words.push(2.0);
                                words.extend(rotation.iter().map(|v| f64::from(*v)));
                                words.extend(position.iter().map(|v| f64::from(*v)));
                            }
                            sw_proto::world::BodyMotion::Unchanged { kind } => words.push(f64::from(*kind)),
                        }
                    }
                    decoded.push((vehicle_id, u.tick, words));
                }
            }
        }
    }
    for file in files {
        let trajectory = std::fs::read_to_string(&file).unwrap();
        let vehicle: u32 = trajectory.lines().find_map(|l| l.strip_prefix("vehicle ")).expect("a vehicle line").parse().unwrap();
        let (from, to): (u32, u32) = {
            let ticks: Vec<u32> = trajectory.lines().filter_map(|l| l.strip_prefix("motion ")).map(|l| l.split(' ').next().unwrap().parse().unwrap()).collect();
            (*ticks.first().expect("motion"), *ticks.last().unwrap())
        };
        let written: Vec<(u32, Vec<f64>)> = trajectory
            .lines()
            .filter_map(|l| l.strip_prefix("motion "))
            .map(|l| {
                let mut words = l.split(' ').map(|w| w.parse::<f64>().unwrap());
                (words.next().unwrap() as u32, words.collect())
            })
            .collect();
        let name = file.file_name().unwrap().to_string_lossy().into_owned();
        let mine: Vec<&(u32, u32, Vec<f64>)> = decoded.iter().filter(|(v, t, _)| *v == vehicle && (from..=to).contains(t)).collect();
        if mine.is_empty() {
            // Another recording than the one the file was made from.
            let mut there: BTreeMap<u32, (usize, u32, u32)> = BTreeMap::new();
            for (v, t, _) in &decoded {
                let e = there.entry(*v).or_insert((0, *t, *t));
                *e = (e.0 + 1, e.1.min(*t), e.2.max(*t));
            }
            eprintln!("vehicle {vehicle} of {name}: not in {path} (it has, by vehicle, events / first tick / last tick: {there:?}): not checked");
            continue;
        }
        for (_, tick, words) in &mine {
            assert!(written.iter().any(|(t, w)| t == tick && w == words), "{name}: the event of tick {tick} is not in it as decoded: {words:?}");
        }
        eprintln!("vehicle {vehicle}: {} event(s) in {name}, {} of them reached by the decoder, all the same", written.len(), mine.len());
    }
}

/// What a recording says about vehicles, printed for reading: run with
/// `--nocapture`. `SW_VEHICLES_FROM` (default 0) leaves out vehicles with
/// lower ids, such as the ones standing in the world from the start;
/// `SW_VEHICLES_DIGITS` (default 2) is how many decimals positions are
/// printed with, and from 4 on the rotations are printed too.
#[test]
fn recorded_vehicles_are_reported() {
    let Ok(path) = std::env::var("SW_CAPTURE") else { return };
    let from: u32 = std::env::var("SW_VEHICLES_FROM").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
    let digits: usize = std::env::var("SW_VEHICLES_DIGITS").ok().and_then(|v| v.parse().ok()).unwrap_or(2);
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let hex = |b: &[u8], n: usize| b.iter().take(n).map(|x| format!("{x:02x}")).collect::<String>();
    let place = |kind: u8, position: [f64; 3], rotation: [f32; 4]| {
        let [x, y, z] = position;
        let rotation = if digits >= 4 { format!(" rot {rotation:?}") } else { String::new() };
        format!("{kind}@({x:.digits$},{y:.digits$},{z:.digits$}){rotation}")
    };
    let mut motion: BTreeMap<u32, Vec<String>> = BTreeMap::new();
    let mut unknown: BTreeMap<u32, usize> = BTreeMap::new();
    for line in text.lines() {
        // What the recording's own client asked the original to spawn
        // (`debug_spawn_vehicle`: a matrix of 16 f64, then a file name).
        if field(line, "dir") == Some("c2s") {
            let bytes = unhex(field(line, "hex").expect("hex field"));
            for m in &sw_proto::decode_old(&bytes).messages {
                let Message::Request(r) = m else { continue };
                for request in &r.requests.items {
                    let sw_proto::Request::Other { type_id: 35, body } = request else { continue };
                    let matrix: Vec<f64> =
                        body.chunks_exact(8).take(16).map(|c| f64::from_le_bytes(c.try_into().unwrap())).collect();
                    let name = String::from_utf8_lossy(body.get(130..).unwrap_or_default()).into_owned();
                    eprintln!("debug_spawn_vehicle {name:?} at {:?}, axes {:?}", &matrix[12..15], &matrix[..12]);
                }
            }
            continue;
        }
        if field(line, "dir") != Some("s2c") {
            continue;
        }
        let bytes = unhex(field(line, "hex").expect("hex field"));
        if bytes.len() < 8 {
            continue;
        }
        let decoded = sw_proto::decode_old(&bytes);
        for m in &decoded.messages {
            match m {
                Message::SetVehicleData(d) if d.vehicle_id >= from => {
                    let text = sw_proto::pack::unpack(&d.definition).unwrap_or_default();
                    // For working on the state's layout: what the vehicle is
                    // and the state the original sent for it, side by side.
                    if let Ok(dir) = std::env::var("SW_DUMP_DIR") {
                        let dir = std::path::Path::new(&dir);
                        let name = |what: &str| dir.join(format!("vehicle-{}-{}-{what}", d.vehicle_id, d.state.iter().filter(|b| **b != 0).count()));
                        std::fs::write(name("definition.xml"), &text).unwrap();
                        std::fs::write(name("state.bin"), &d.state).unwrap();
                    }
                    eprintln!(
                        "vehicle {}: set_vehicle_data: first spawn {}, player created {}, definition {} bytes packed / {} of text, bins {}, state {} bytes ({} of them not zero)",
                        d.vehicle_id,
                        d.is_first_spawn,
                        d.player_created,
                        d.definition.len(),
                        text.len(),
                        d.bins.len(),
                        d.state.len(),
                        d.state.iter().filter(|b| **b != 0).count()
                    );
                }
                Message::Update(u) => {
                    if let Some(t) = first_unknown_type(&u.events) {
                        *unknown.entry(t).or_default() += 1;
                    }
                    let Some(events) = u.events.events() else { continue };
                    // The order of what an update with a vehicle or a rope
                    // carries, and each rope event (185, 186).
                    if events.iter().any(|e| matches!(e, Event::AddVehicle(_) | Event::CreateRope { .. })) {
                        eprintln!("tick {}: update of {:?}", u.tick, events.iter().map(Event::type_id).collect::<Vec<_>>());
                    }
                    for e in events.iter().filter(|e| matches!(e, Event::CreateRope { .. } | Event::SyncRope { .. })) {
                        eprintln!("tick {}: {e:?}", u.tick);
                    }
                    for e in events {
                        match e {
                            Event::AddVehicle(v) if v.vehicle_id >= from => eprintln!(
                                "vehicle {}: add_vehicle at tick {}: group {}, at {:?} rot {:?}, map {}, static {}, render {}, first {}, editable {}, invulnerable {}, structure {}, grid {:?}",
                                v.vehicle_id,
                                u.tick,
                                v.group_id,
                                v.transform.pos,
                                v.transform.rot,
                                v.map_code,
                                v.is_static,
                                v.is_render_vehicle,
                                v.is_first_spawn,
                                v.is_editable,
                                v.is_invulnerable,
                                v.structure,
                                String::from_utf8_lossy(&v.edit_grid_id)
                            ),
                            Event::RemoveVehicle { vehicle_id } if vehicle_id >= from => {
                                eprintln!("vehicle {vehicle_id}: remove_vehicle at tick {}", u.tick)
                            }
                            Event::SetInitialVehicleState { vehicle_id, delta } if vehicle_id >= from => eprintln!(
                                "vehicle {vehicle_id}: set_initial_vehicle_state at tick {}: {} bytes: {}",
                                u.tick,
                                delta.len(),
                                hex(&delta, 24)
                            ),
                            Event::DeltaUpdateVehicleState { vehicle_id, delta } if vehicle_id >= from => motion
                                .entry(vehicle_id)
                                .or_default()
                                .push(format!("  tick {}: delta of {} bytes: {}", u.tick, delta.len(), hex(&delta, 16))),
                            Event::SyncVehiclePhysics { vehicle_id, data } if vehicle_id >= from => {
                                let block = sw_proto::pack::unpack(&data).unwrap_or_default();
                                eprintln!(
                                    "vehicle {vehicle_id}: sync_vehicle_physics at tick {}: {} bytes packed, {} unpacked (128 + {} x 64{})",
                                    u.tick,
                                    data.len(),
                                    block.len(),
                                    block.len().saturating_sub(128) / 64,
                                    if block.len() % 64 == 0 { String::new() } else { format!(" + {}", block.len() % 64) }
                                );
                                // Where the vehicle is said to be, and its
                                // first body with its parts.
                                let parts = block.len().saturating_sub(256) / 64;
                                if let Some(p) = VehiclePhysics::decode(&block, &[(true, parts)]) {
                                    let [x, y, z] = [p.transform[12], p.transform[13], p.transform[14]];
                                    let body = &p.bodies[0];
                                    let rigid = body.rigid.map(|r| place(1, r.position, r.rotation)).unwrap_or_default();
                                    eprintln!(
                                        "    vehicle at ({x:.digits$},{y:.digits$},{z:.digits$}), local transform at {:?}, body {rigid}, parts {}",
                                        &body.local_transform[12..15],
                                        body.parts.iter().filter_map(|p| match p { sw_proto::world::PartPhysics::Rigid(r) => Some(place(2, r.position, r.rotation)), _ => None }).collect::<Vec<_>>().join(" ")
                                    );
                                }
                            }
                            Event::SetVehicleBodyMotionState { vehicle_id, due_tick, bodies } if vehicle_id >= from => {
                                let kinds: Vec<String> = bodies
                                    .iter()
                                    .map(|b| match b {
                                        sw_proto::world::BodyMotion::Absolute { position, rotation } => {
                                            place(1, *position, *rotation)
                                        }
                                        sw_proto::world::BodyMotion::Relative { position, rotation } => {
                                            place(2, position.map(f64::from), *rotation)
                                        }
                                        sw_proto::world::BodyMotion::Unchanged { kind } => kind.to_string(),
                                    })
                                    .collect();
                                motion.entry(vehicle_id).or_default().push(format!(
                                    "  tick {}: bodies due {} (+{}): {} element(s): {}",
                                    u.tick,
                                    due_tick,
                                    due_tick.wrapping_sub(u.tick),
                                    bodies.len(),
                                    kinds.join(" ")
                                ));
                            }
                            _ => {}
                        }
                    }
                }
                _ => {}
            }
        }
    }
    for (vehicle, lines) in &motion {
        eprintln!("vehicle {vehicle}: {} update(s) of its bodies and state", lines.len());
        let shown: usize = std::env::var("SW_VEHICLES_SHOWN").ok().and_then(|v| v.parse().ok()).unwrap_or(40);
        for l in lines.iter().take(shown) {
            eprintln!("vehicle {vehicle}:{l}");
        }
        if lines.len() > shown {
            eprintln!("  ... and {} more; the last:", lines.len() - shown);
            eprintln!("vehicle {vehicle}:{}", lines[lines.len() - 1]);
        }
    }
    eprintln!("packets stopped at an event type that is not ported (type: packets): {unknown:?}");
}

#[test]
fn recorded_server_packets_survive_a_round_trip() {
    let Ok(path) = std::env::var("SW_CAPTURE") else {
        eprintln!("SW_CAPTURE is not set: nothing checked");
        return;
    };
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"));

    let (mut packets, mut exact, mut world_events, mut body_states) = (0, 0, 0, 0);
    let (mut definitions, mut vehicle_physics) = (0, 0);
    let mut seen: BTreeMap<&'static str, usize> = BTreeMap::new();
    let mut objects: BTreeMap<u32, usize> = BTreeMap::new();
    let mut unknown: BTreeMap<u32, usize> = BTreeMap::new();
    for line in text.lines() {
        if field(line, "dir") != Some("s2c") {
            continue;
        }
        let bytes = unhex(field(line, "hex").expect("hex field"));
        if bytes.len() < 8 {
            continue; // one-byte connection control
        }
        packets += 1;
        let decoded = sw_proto::decode_old(&bytes);
        assert!(!decoded.truncated, "a recorded packet reads as cut short");
        if decoded.stop != Stop::Complete {
            for m in &decoded.messages {
                if let Message::Update(u) = m {
                    if let Some(t) = first_unknown_type(&u.events) {
                        *unknown.entry(t).or_default() += 1;
                    }
                }
            }
            continue;
        }
        assert!(decoded.is_clean(), "decoded to the end but with bytes left over");
        // Bytes -> messages -> bytes: as long, with the events' numbers of
        // today, and the same messages again.
        let again = sw_proto::encode(&decoded.messages).unwrap();
        assert_eq!(again.len(), bytes.len(), "re-encoded packet differs in length");
        assert_eq!(sw_proto::decode(&again), decoded, "re-encoded packet differs");
        // Events -> typed -> events.
        for m in &decoded.messages {
            // What a vehicle is made of comes packed, and is XML text.
            if let Message::SetVehicleData(data) = m {
                let text = sw_proto::pack::unpack(&data.definition).expect("a recorded definition unpacks");
                assert!(text.starts_with(b"<?xml") && text.ends_with(b"</vehicle>\n\n"), "a definition is a vehicle document");
                assert_eq!(sw_proto::pack::unpack(&sw_proto::pack::pack(&text)), Some(text));
                definitions += 1;
            }
            let Message::Update(u) = m else { continue };
            let events = u.events.events().expect("a split pool holds only ported types");
            assert_eq!(Pool::from_events(&events).unwrap(), u.events, "re-encoded events differ");
            for e in &events {
                *seen.entry(e.name()).or_default() += 1;
                // Object blobs -> typed -> blobs.
                if let Event::SpawnPlayer { data, .. } | Event::AddObject { data, .. } = e {
                    let object = Object::decode(data).expect("a recorded object blob decodes to its end");
                    assert_eq!(&object.encode().unwrap(), data, "re-encoded object differs");
                    *objects.entry(object.kind()).or_default() += 1;
                }
                // Physics blobs -> typed -> blobs. Only ordinary objects were
                // recorded, and their blob is one body state.
                if let Event::SyncObjectPhysics { data, .. } = e {
                    let state = BodyState::decode(data).expect("a recorded physics blob is one body state");
                    assert_eq!(&state.encode(), data, "re-encoded body state differs");
                    body_states += 1;
                }
                // Vehicle physics -> unpacked -> typed -> the same bytes.
                // The recorded vehicles have one body with a rigid body, and
                // for each component that has one of its own (the wheels
                // and the door of a tractor), 64 bytes more.
                if let Event::SyncVehiclePhysics { data, .. } = e {
                    let block = sw_proto::pack::unpack(data).expect("recorded vehicle physics unpack");
                    let parts = block.len().saturating_sub(256) / 64;
                    let physics = VehiclePhysics::decode(&block, &[(true, parts)]).expect("recorded vehicle physics decode");
                    assert_eq!(physics.encode(), block, "re-encoded vehicle physics differ");
                    assert_eq!(physics.transform[15], 1.0);
                    vehicle_physics += 1;
                }
            }
            world_events = world_events.max(events.len());
        }
        exact += 1;
    }

    eprintln!("{packets} packet(s) from the server, {exact} decoded and re-encoded to the same bytes");
    eprintln!("events seen: {seen:?}");
    eprintln!("objects decoded and re-encoded to the same bytes (type: count): {objects:?}");
    eprintln!("body states decoded and re-encoded to the same bytes: {body_states}");
    eprintln!("vehicle definitions unpacked: {definitions}; vehicle physics unpacked and re-encoded: {vehicle_physics}");
    eprintln!("packets stopped at an event type that is not ported (type: packets): {unknown:?}");
    assert!(packets > 0, "no server packets in {path}");
    // The reply to "client loaded" is by far the largest pool: about a
    // thousand events that are the world.
    assert!(world_events > 1000, "the world packet did not decode; largest pool had {world_events} event(s)");
}
