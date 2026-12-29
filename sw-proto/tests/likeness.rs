//! Every packet of recordings of the original, of either version, read and
//! written again: `SW_CAPTURES` names a file with one recording's path a line.
//! Prints what does not come back, by event type and object kind.

use std::collections::BTreeMap;

use sw_proto::{Event, Message, Object, Pool, Reader, Stop};

fn field<'a>(line: &'a str, key: &str) -> Option<&'a str> {
    let marker = format!("\"{key}\": \"");
    let start = line.find(&marker)? + marker.len();
    let end = line[start..].find('"')?;
    Some(&line[start..start + end])
}

fn unhex(s: &str) -> Vec<u8> {
    (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
}

#[test]
fn recordings_of_both_versions_come_back() {
    let Ok(list) = std::env::var("SW_CAPTURES") else { return };
    for (old, name) in [(true, "v1.15.27"), (false, "v1.15.33")] {
        let (mut files, mut packets, mut stopped, mut unclean, mut other) = (0, 0, 0, 0, 0);
        let mut events: BTreeMap<u32, usize> = BTreeMap::new();
        let mut untyped: BTreeMap<u32, usize> = BTreeMap::new();
        let mut differ: BTreeMap<u32, usize> = BTreeMap::new();
        let mut unread: BTreeMap<u32, usize> = BTreeMap::new();
        let mut objects: BTreeMap<u32, usize> = BTreeMap::new();
        let mut blobs: BTreeMap<u32, usize> = BTreeMap::new();
        for path in std::fs::read_to_string(&list).unwrap().lines() {
            let text = std::fs::read_to_string(path).unwrap();
            // The client says its version in its first packet.
            let first = text.lines().find(|l| field(l, "dir") == Some("c2s")).and_then(|l| field(l, "hex")).unwrap_or("");
            let new = unhex(first).windows(7).any(|w| w == b"1.15.33");
            if new == old {
                continue;
            }
            files += 1;
            for line in text.lines().filter(|l| field(l, "dir") == Some("s2c")) {
                let bytes = unhex(field(line, "hex").unwrap());
                if bytes.len() < 8 {
                    continue;
                }
                packets += 1;
                let d = if old { sw_proto::decode_old(&bytes) } else { sw_proto::decode(&bytes) };
                for m in &d.messages {
                    let Message::Update(u) = m else { continue };
                    let Pool::Items(items) = &u.events else {
                        *unread.entry(u.events.unread_type().unwrap_or(0)).or_default() += 1;
                        continue;
                    };
                    for it in items {
                        *events.entry(it.type_id).or_default() += 1;
                        let mut r = Reader::new(&it.body);
                        let Some(e) = Event::decode_body(it.type_id, &mut r) else {
                            *untyped.entry(it.type_id).or_default() += 1;
                            continue;
                        };
                        if r.truncated() || r.remaining() != 0 || e.to_item().map_or(true, |again| again != *it) {
                            *differ.entry(it.type_id).or_default() += 1;
                        }
                        if let Event::SpawnPlayer { data, .. } | Event::AddObject { data, .. } = &e {
                            match Object::decode(data) {
                                Some(o) => {
                                    *objects.entry(o.kind()).or_default() += 1;
                                    if o.encode().map_or(true, |again| again != *data) {
                                        *blobs.entry(o.kind()).or_default() += 1;
                                    }
                                }
                                None => *blobs.entry(u32::MAX).or_default() += 1,
                            }
                        }
                    }
                }
                if d.stop != Stop::Complete {
                    stopped += 1;
                    continue;
                }
                if !d.is_clean() || d.trailing != 0 {
                    unclean += 1;
                }
                let again = sw_proto::encode(&d.messages).unwrap();
                if if old { again.len() != bytes.len() } else { again != bytes } {
                    other += 1;
                }
            }
        }
        println!("{name}: {files} recordings, {packets} packets; {stopped} not read to the end, {unclean} with bytes over, {other} written otherwise");
        println!("  event types seen {}, items {}", events.len(), events.values().sum::<usize>());
        println!("  pools stopped at type: {unread:?}");
        println!("  passed over, not typed: {untyped:?}");
        println!("  typed and written otherwise: {differ:?}");
        println!("  object blobs {objects:?}, written otherwise {blobs:?}");
    }
}
