//! Replaying a recorded session of the original server.
//!
//! `tools/capture_original.py` records every buffer the original server sends
//! to a joining client. Until the world data is generated here, the server can
//! send that recording back as it is: the reply to the handshake, the big
//! packet that answers "client loaded" (the whole world in about a thousand
//! events), and the updates that followed, including "ready to spawn".
//!
//! The recording was made for one client, so everything in it speaks of that
//! client: its peer id, its name, its character. Whoever joins a replaying
//! server is told it is that peer and is alone in the recorded world; nothing
//! it does there reaches the server's state or other players.
//!
//! Recordings of servers up to v1.15.27 are brought up to today's protocol
//! as they are read ([`Older`]): their events were numbered otherwise, and
//! where the vehicles are came as events rather than as message 18.

use std::collections::HashMap;
use std::path::Path;

use sw_proto::event::OLD_BODY_MOTION;
use sw_proto::world::BodyMotion;
use sw_proto::{Event, Message, Pool, Reader, TransformStream, VehicleMotion};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// A packet of exactly one update, `{1, 8, tick, delta, events}`. It is
    /// sent with the tick and delta of the moment it is replayed.
    Update,
    /// An update holding only `notify_ready_to_spawn`. The original sends it
    /// once the client has said it is waiting to spawn, so replay holds it,
    /// and everything recorded after it, until the client has asked.
    ReadyToSpawn,
    /// Any other packet. Sent untouched.
    Other,
}

/// One packet the original sent after the world.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Recorded {
    /// The original server's tick when it sent this.
    pub tick: u32,
    pub kind: Kind,
    pub bytes: Vec<u8>,
    /// Where a message 18 after the update begins in `bytes` (its body).
    stream_at: Option<usize>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Replay {
    /// Peer id the original assigned to the recorded client.
    pub peer_id: u16,
    /// The `s2c_handshake` packet.
    pub handshake_reply: Vec<u8>,
    /// The packet answering `c2s_set_loaded`: network tick, the update with
    /// the world in it, connected players.
    pub world: Vec<u8>,
    /// Tick of the update inside [`world`](Self::world).
    pub world_tick: u32,
    /// What followed, in order. Updates without events are left out: the
    /// server sends its own for the ticks in between.
    pub later: Vec<Recorded>,
}

fn u32_at(bytes: &[u8], offset: usize) -> Option<u32> {
    bytes.get(offset..offset + 4).map(|b| u32::from_le_bytes(b.try_into().unwrap()))
}

fn unhex(s: &str) -> Option<Vec<u8>> {
    if s.len() % 2 != 0 {
        return None;
    }
    (0..s.len()).step_by(2).map(|i| u8::from_str_radix(s.get(i..i + 2)?, 16).ok()).collect()
}

/// The value of a string field in one line of the capture (flat JSON objects
/// written by Python's `json.dumps`, so `"key": "value"`, and no escapes in
/// the two fields read here).
fn field<'a>(line: &'a str, key: &str) -> Option<&'a str> {
    let marker = format!("\"{key}\": \"");
    let start = line.find(&marker)? + marker.len();
    let end = line[start..].find('"')?;
    Some(&line[start..start + end])
}

/// Number of events and type of the first one in a single-update packet.
pub fn update_events(bytes: &[u8]) -> (u32, Option<u32>) {
    (u32_at(bytes, 16).unwrap_or(0), u32_at(bytes, 20))
}

impl Recorded {
    /// The packet as it goes out at `tick`, `delta_ms` after the previous one.
    pub fn stamped(&self, tick: u32, delta_ms: u32) -> Vec<u8> {
        let mut out = self.bytes.clone();
        if self.kind != Kind::Other {
            out[8..12].copy_from_slice(&tick.to_le_bytes());
            out[12..16].copy_from_slice(&delta_ms.to_le_bytes());
        }
        // Message 18: its tick, the length of the blob, the tick again.
        for at in self.stream_at.iter().flat_map(|at| [*at, at + 8]) {
            out[at..at + 4].copy_from_slice(&tick.to_le_bytes());
        }
        out
    }
}

/// The version a recorded client greeted the server with, as the last of
/// its numbers.
fn version(text: &str) -> Option<u32> {
    text.lines().filter(|l| field(l, "dir") == Some("c2s")).find_map(|l| {
        let bytes = field(l, "hex").and_then(unhex)?;
        sw_proto::decode(&bytes).messages.iter().find_map(|m| match m {
            Message::Handshake(h) => std::str::from_utf8(&h.version).ok()?.strip_prefix("v1.15.")?.parse().ok(),
            _ => None,
        })
    })
}

/// Whether a recording is of a server up to v1.15.27: by its client's
/// version, else by which numbering of the events its packets can be read
/// with.
fn is_older(text: &str) -> bool {
    if let Some(version) = version(text) {
        return version < 28;
    }
    let (mut only_old, mut only_new) = (0, 0);
    for line in text.lines().filter(|l| field(l, "dir") == Some("s2c")) {
        let Some(bytes) = field(line, "hex").and_then(unhex) else { continue };
        let clean = |d: sw_proto::Decoded| d.is_clean() && d.trailing == 0;
        match (clean(sw_proto::decode_old(&bytes)), clean(sw_proto::decode(&bytes))) {
            (true, false) => only_old += 1,
            (false, true) => only_new += 1,
            _ => {}
        }
    }
    only_old > only_new
}

/// Brings the packets of a recording of an older server up to date.
#[derive(Default)]
struct Older {
    /// How many bodies each vehicle has: event 129 told the wheels and
    /// other parts after them, message 18 does not.
    bodies: HashMap<u32, usize>,
    /// Where each vehicle was last told to be, by body: in the world for
    /// the first told so (the reference), from there for the others.
    places: HashMap<u32, Vec<BodyMotion>>,
}

impl Older {
    fn new(text: &str) -> Older {
        let mut bodies = HashMap::new();
        for line in text.lines().filter(|l| field(l, "dir") == Some("s2c")) {
            let Some(bytes) = field(line, "hex").and_then(unhex) else { continue };
            // {count, 12, ...}: a packet of its own.
            if u32_at(&bytes, 4) != Some(12) {
                continue;
            }
            for message in sw_proto::decode_old(&bytes).messages {
                if let Message::SetVehicleData(d) = message {
                    bodies.extend(crate::vehicle::bodies_in(&d.definition).map(|n| (d.vehicle_id, n)));
                }
            }
        }
        Older { bodies, places: HashMap::new() }
    }

    /// The packet as a server of today would have sent it. One that cannot
    /// be read stays as it is.
    fn converted(&mut self, bytes: Vec<u8>) -> Vec<u8> {
        let old = sw_proto::decode_old(&bytes);
        if !old.is_clean() {
            return bytes;
        }
        let mut messages = Vec::with_capacity(old.messages.len() + 1);
        for mut message in old.messages {
            let mut stream = None;
            if let Message::Update(update) = &mut message {
                if let Pool::Items(items) = &mut update.events {
                    let tick = update.tick;
                    let mut vehicles = Vec::new();
                    items.retain(|item| {
                        if item.type_id != OLD_BODY_MOTION {
                            return true;
                        }
                        let event = Event::decode_body(item.type_id, &mut Reader::new(&item.body));
                        if let Some(Event::SetVehicleBodyMotionState { vehicle_id, due_tick, bodies }) = event {
                            vehicles.extend(self.motion(vehicle_id, due_tick.wrapping_sub(tick), &bodies));
                        }
                        false
                    });
                    stream = (!vehicles.is_empty()).then_some(Message::TransformStream(TransformStream { tick, vehicles }));
                }
            }
            messages.push(message);
            messages.extend(stream);
        }
        sw_proto::encode(&messages).unwrap_or(bytes)
    }

    fn motion(&mut self, vehicle_id: u32, interval: u32, told: &[BodyMotion]) -> Option<VehicleMotion> {
        let count = self.bodies.get(&vehicle_id).copied().unwrap_or(told.len()).min(told.len());
        let places = self.places.entry(vehicle_id).or_default();
        places.resize(count, BodyMotion::Unchanged { kind: 0 });
        for (place, told) in places.iter_mut().zip(told) {
            if !matches!(told, BodyMotion::Unchanged { .. }) {
                *place = told.clone();
            }
        }
        // Without a body told in the world all are (a static vehicle's).
        let reference = places.iter().position(|p| matches!(p, BodyMotion::Absolute { .. }));
        let first = match places.get(reference.unwrap_or(0))? {
            BodyMotion::Absolute { rotation, position } => (*rotation, *position),
            BodyMotion::Relative { rotation, position } => (*rotation, position.map(f64::from)),
            BodyMotion::Unchanged { .. } => return None,
        };
        let at = reference.unwrap_or(0);
        let others = places.iter().enumerate().filter(|(i, _)| *i != at).map(|(_, p)| match p {
            BodyMotion::Relative { rotation, position } if reference.is_some() => Some((*rotation, *position)),
            _ => None,
        });
        Some(VehicleMotion {
            vehicle_id,
            interval: interval.min(0xFFFF) as u16,
            resting: false,
            reference: at as u16,
            place: first,
            others: others.collect::<Option<_>>()?,
        })
    }
}

/// Where the body of a message 18 behind the first update of a packet is.
fn stream_after_update(bytes: &[u8]) -> Option<usize> {
    let decoded = sw_proto::decode(bytes);
    let [Message::Update(_), stream @ Message::TransformStream(_)] = &decoded.messages[..] else { return None };
    let alone = sw_proto::encode(std::slice::from_ref(stream)).ok()?;
    // {count, id, body}
    Some(bytes.len() - (alone.len() - 8))
}

impl Replay {
    /// Builds a replay from the text of a capture file (JSON lines).
    pub fn from_capture(text: &str) -> Result<Replay, String> {
        let mut handshake_reply = None;
        let mut world: Option<(Vec<u8>, u32)> = None;
        let mut later: Vec<Recorded> = Vec::new();
        let mut last_tick = 0;
        let mut older = is_older(text).then(|| Older::new(text));
        for (number, line) in text.lines().enumerate() {
            if field(line, "dir") != Some("s2c") {
                continue;
            }
            let bytes = field(line, "hex")
                .and_then(unhex)
                .ok_or_else(|| format!("line {}: no usable \"hex\" field", number + 1))?;
            let bytes = match &mut older {
                Some(older) => older.converted(bytes),
                None => bytes,
            };
            let (count, first) = (u32_at(&bytes, 0), u32_at(&bytes, 4));
            if world.is_none() {
                match first {
                    Some(7) if handshake_reply.is_none() => handshake_reply = Some(bytes),
                    // {count, 9, tick - 1, ?, 8, tick, delta, events...}
                    Some(9) if u32_at(&bytes, 16) == Some(8) => {
                        let tick = u32_at(&bytes, 20).ok_or("the world packet is cut short")?;
                        last_tick = tick;
                        world = Some((bytes, tick));
                    }
                    // One-byte connection control and anything unexpected.
                    _ => {}
                }
                continue;
            }
            // {1, 8, tick, delta, event count, events...}, or with a message
            // 18 behind it.
            let stream_at = (first == Some(8) && count == Some(2)).then(|| stream_after_update(&bytes)).flatten();
            if first == Some(8) && (count == Some(1) || stream_at.is_some()) && bytes.len() >= 20 {
                let tick = u32_at(&bytes, 8).unwrap_or(last_tick);
                let (events, first_type) = update_events(&bytes);
                if events == 0 && stream_at.is_none() {
                    continue;
                }
                last_tick = tick;
                let kind = match (bytes.len(), events, first_type) {
                    (24, 1, Some(9)) => Kind::ReadyToSpawn,
                    _ => Kind::Update,
                };
                later.push(Recorded { tick, kind, bytes, stream_at });
            } else if bytes.len() >= 8 {
                later.push(Recorded { tick: last_tick, kind: Kind::Other, bytes, stream_at: None });
            }
        }
        let handshake_reply = handshake_reply.ok_or("the capture has no handshake reply (message id 7)")?;
        let (world, world_tick) =
            world.ok_or("the capture has no reply to \"client loaded\" (a packet starting with message id 9)")?;
        let peer_id = u32_at(&handshake_reply, 12).ok_or("the handshake reply is cut short")? as u16;
        Ok(Replay { peer_id, handshake_reply, world, world_tick, later })
    }

    pub fn load(path: &Path) -> Result<Replay, String> {
        let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
        Replay::from_capture(&text)
    }

    /// Ticks between the world packet and the recorded "ready to spawn".
    pub fn ready_to_spawn_after_ticks(&self) -> Option<u32> {
        self.later.iter().find(|r| r.kind == Kind::ReadyToSpawn).map(|r| r.tick.wrapping_sub(self.world_tick))
    }

    /// One-line description for the log.
    pub fn summary(&self) -> String {
        format!(
            "recorded peer id {}, handshake reply {} bytes, world {} bytes at tick {}, then {} packet(s) over {} tick(s); ready to spawn {}",
            self.peer_id,
            self.handshake_reply.len(),
            self.world.len(),
            self.world_tick,
            self.later.len(),
            self.later.last().map_or(0, |r| r.tick.wrapping_sub(self.world_tick)),
            match self.ready_to_spawn_after_ticks() {
                Some(n) => format!("{n} tick(s) after the world"),
                None => "is not in the recording".to_owned(),
            }
        )
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    fn hex(bytes: &[u8]) -> String {
        bytes.iter().map(|b| format!("{b:02x}")).collect()
    }

    fn line(dir: &str, channel: u32, bytes: &[u8]) -> String {
        format!(
            "{{\"n\": 0, \"t\": 0.5, \"dir\": \"{dir}\", \"ch\": {channel}, \"len\": {}, \"hex\": \"{}\"}}",
            bytes.len(),
            hex(bytes)
        )
    }

    pub(crate) fn words(values: &[u32]) -> Vec<u8> {
        values.iter().flat_map(|v| v.to_le_bytes()).collect()
    }

    /// A miniature capture with the shape of a real one: the world at tick
    /// 452, an update at 453, "ready to spawn" at 490, an update at 575.
    pub(crate) fn sample() -> Replay {
        Replay::from_capture(&sample_text()).unwrap()
    }

    fn sample_text() -> String {
        let reply = words(&[1, 7, 0x55, 1, 0x66, 4, 0, 0]);
        let world = [words(&[3, 9, 451, 450, 8, 452, 0, 1, 98, 20000, 0]), words(&[10]), vec![0, 0]].concat();
        [
            line("s2c", 15, &[1]),
            line("c2s", 0, &words(&[1, 1])),
            line("s2c", 0, &reply),
            line("s2c", 0, &world),
            line("s2c", 0, &words(&[1, 8, 453, 3, 1, 104, 7])),
            line("s2c", 0, &words(&[1, 8, 454, 17, 0])),
            line("s2c", 0, &words(&[1, 8, 490, 16, 1, 9])),
            line("c2s", 0, &words(&[1, 3])),
            line("s2c", 0, &words(&[1, 8, 575, 16, 2, 77, 1, 2])),
        ]
        .join("\n")
    }

    #[test]
    fn a_capture_becomes_reply_world_and_later_packets() {
        let r = sample();
        assert_eq!(r.peer_id, 1);
        assert_eq!(r.handshake_reply, words(&[1, 7, 0x55, 1, 0x66, 4, 0, 0]));
        assert_eq!(r.world_tick, 452);
        assert_eq!(&r.world[..8], words(&[3, 9]));
        let later: Vec<(u32, Kind)> = r.later.iter().map(|p| (p.tick, p.kind)).collect();
        assert_eq!(
            later,
            [(453, Kind::Update), (490, Kind::ReadyToSpawn), (575, Kind::Update)],
            "the update without events is left out"
        );
        assert_eq!(r.ready_to_spawn_after_ticks(), Some(38));
        assert_eq!(
            r.summary(),
            "recorded peer id 1, handshake reply 32 bytes, world 50 bytes at tick 452, then 3 packet(s) over 123 tick(s); \
             ready to spawn 38 tick(s) after the world"
        );
    }

    #[test]
    fn packets_that_are_not_single_updates_are_kept_as_they_are() {
        let text = [sample_text(), line("s2c", 0, &words(&[2, 8, 600, 16, 0, 11]))].join("\n");
        let r = Replay::from_capture(&text).unwrap();
        let last = r.later.last().unwrap();
        assert_eq!((last.tick, last.kind), (575, Kind::Other), "placed after the update it followed");
        assert_eq!(last.stamped(1000, 33), last.bytes);
    }

    /// What a server of v1.15.26 told of a vehicle with one body and a
    /// wheel comes out as today's.
    #[test]
    fn a_recording_of_an_older_server_is_brought_up_to_date() {
        let quarter = std::f32::consts::FRAC_1_SQRT_2;
        let motion = |due, bodies| {
            let item = Event::SetVehicleBodyMotionState { vehicle_id: 7, due_tick: due, bodies }.to_item().unwrap();
            [words(&[129]), item.body].concat()
        };
        let place = BodyMotion::Absolute { rotation: [0.0, quarter, 0.0, quarter], position: [1.0, 2.0, 3.0] };
        let wheel = BodyMotion::Relative { rotation: [0.0, 0.0, 0.0, 1.0], position: [0.5, 0.0, 0.0] };
        let data = Message::SetVehicleData(sw_proto::SetVehicleData {
            vehicle_id: 7,
            definition: sw_proto::pack::pack(b"<vehicle><bodies><body unique_id=\"1\"></body></bodies></vehicle>"),
            ..Default::default()
        });
        let text = [
            sample_text(),
            line("s2c", 0, &[words(&[1, 8, 600, 16, 1]), motion(605, vec![place, wheel])].concat()),
            line("s2c", 1, &sw_proto::encode(&[data]).unwrap()),
            line("s2c", 0, &[words(&[1, 8, 606, 16, 1]), motion(611, vec![BodyMotion::Unchanged { kind: 0 }, BodyMotion::Unchanged { kind: 0 }])].concat()),
        ]
        .join("\n");
        let r = Replay::from_capture(&text).unwrap();
        let told: Vec<TransformStream> = r
            .later
            .iter()
            .flat_map(|p| sw_proto::decode(&p.stamped(p.tick + 1000, 16)).messages)
            .filter_map(|m| if let Message::TransformStream(s) = m { Some(s) } else { None })
            .collect();
        let v = VehicleMotion { vehicle_id: 7, interval: 5, resting: false, reference: 0, place: ([0.0, quarter, 0.0, quarter], [1.0, 2.0, 3.0]), others: vec![] };
        let at = |tick| TransformStream { tick, vehicles: vec![v.clone()] };
        assert_eq!(told, [at(1600), at(1606)]);
    }

    #[test]
    fn incomplete_captures_are_rejected_with_a_reason() {
        assert!(Replay::from_capture("").unwrap_err().contains("no handshake reply"));
        let only_reply = line("s2c", 0, &words(&[1, 7, 0, 1]));
        assert!(Replay::from_capture(&only_reply).unwrap_err().contains("client loaded"));
        let bad = "{\"dir\": \"s2c\", \"hex\": \"0g\"}";
        assert!(Replay::from_capture(bad).unwrap_err().contains("line 1"));
    }

    #[test]
    fn stamping_changes_only_tick_and_delta() {
        let r = sample();
        assert_eq!(r.later[1].stamped(1000, 33), words(&[1, 8, 1000, 33, 1, 9]));
        assert_eq!(r.later[2].stamped(7, 0), words(&[1, 8, 7, 0, 2, 77, 1, 2]));
        assert_eq!(update_events(&r.later[2].bytes), (2, Some(77)));
    }
}
