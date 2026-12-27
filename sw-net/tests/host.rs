use sw_net::frame::{self, MAX_FRAGMENT_PAYLOAD};
use sw_net::memory::MemoryLink;
use sw_net::DisconnectReason::*;
use sw_net::{control, Event, Host, HostConfig, CONTROL_CHANNEL};

fn gone(peer_id: u16, reason: sw_net::DisconnectReason) -> Event {
    Event::Disconnected { peer_id, reason }
}

const ALICE: u64 = 76561198000000001;
const BOB: u64 = 76561198000000002;

fn events(host: &mut Host) -> Vec<Event> {
    std::iter::from_fn(|| host.next_event()).collect()
}

/// Host with one connected client; the accept byte is already consumed.
fn connected(account: u64) -> (Host, MemoryLink) {
    let mut host = Host::default();
    let mut link = MemoryLink::new();
    link.deliver(account, CONTROL_CHANNEL, &[control::CONNECT]);
    host.poll(&mut link, 0);
    assert_eq!(events(&mut host), [Event::Connected { peer_id: 1, account }]);
    link.take_sent();
    (host, link)
}

#[test]
fn connect_is_accepted_and_assigned_peer_ids_from_one() {
    let mut host = Host::default();
    let mut link = MemoryLink::new();
    link.deliver(ALICE, CONTROL_CHANNEL, &[control::CONNECT]);
    link.deliver(BOB, CONTROL_CHANNEL, &[control::CONNECT]);
    host.poll(&mut link, 0);
    assert_eq!(
        events(&mut host),
        [
            Event::Connected { peer_id: 1, account: ALICE },
            Event::Connected { peer_id: 2, account: BOB },
        ]
    );
    let sent = link.take_sent();
    assert_eq!(sent.len(), 2);
    for (s, account) in sent.iter().zip([ALICE, BOB]) {
        assert_eq!((s.account, s.channel, s.no_nagle), (account, CONTROL_CHANNEL, true));
        assert_eq!(s.data, [control::ACCEPT]);
    }
    assert_eq!(host.account(2), Some(BOB));
    assert_eq!(host.connection_count(), 2);
}

#[test]
fn repeated_connect_is_acknowledged_without_a_new_peer() {
    let (mut host, mut link) = connected(ALICE);
    link.deliver(ALICE, CONTROL_CHANNEL, &[control::CONNECT]);
    host.poll(&mut link, 10);
    assert!(events(&mut host).is_empty());
    assert_eq!(link.take_sent()[0].data, [control::ACCEPT]);
    assert_eq!(host.connection_count(), 1);
}

#[test]
fn data_from_strangers_and_malformed_control_is_ignored() {
    let mut host = Host::default();
    let mut link = MemoryLink::new();
    link.deliver_buffer(ALICE, 0, b"hi");
    link.deliver(ALICE, CONTROL_CHANNEL, &[control::KEEPALIVE]);
    link.deliver(ALICE, CONTROL_CHANNEL, &[control::DISCONNECT]);
    link.deliver(ALICE, CONTROL_CHANNEL, &[control::CONNECT, 0]); // two bytes
    link.deliver(ALICE, CONTROL_CHANNEL, &[]);
    link.deliver(ALICE, 9, b"not a channel the host reads");
    host.poll(&mut link, 0);
    assert!(events(&mut host).is_empty());
    assert!(link.sent.is_empty());
    assert_eq!(host.connection_count(), 0);
}

#[test]
fn fragmented_buffers_arrive_whole_on_any_data_channel() {
    let (mut host, mut link) = connected(ALICE);
    let big: Vec<u8> = (0..MAX_FRAGMENT_PAYLOAD + 77).map(|i| (i % 253) as u8).collect();
    link.deliver_buffer(ALICE, 0, b"first");
    link.deliver_buffer(ALICE, 7, &big);
    // Channels are independent: interleave a fragmented buffer on 3 with a
    // small one on 4.
    let frags = frame::fragments(&big);
    link.deliver(ALICE, 3, &frags[0]);
    link.deliver_buffer(ALICE, 4, b"between");
    link.deliver(ALICE, 3, &frags[1]);
    host.poll(&mut link, 5);
    assert_eq!(
        events(&mut host),
        [
            Event::Data { peer_id: 1, data: b"first".to_vec() },
            Event::Data { peer_id: 1, data: big.clone() },
            Event::Data { peer_id: 1, data: b"between".to_vec() },
            Event::Data { peer_id: 1, data: big },
        ]
    );
}

#[test]
fn outgoing_buffers_are_fragmented_and_flagged_like_the_original() {
    let (mut host, mut link) = connected(ALICE);
    let big: Vec<u8> = (0..MAX_FRAGMENT_PAYLOAD * 2 + 5).map(|i| (i % 241) as u8).collect();
    assert!(host.send(1, 0, b"small".to_vec()));
    assert!(host.send(1, 1, big.clone()));
    host.poll(&mut link, 1);
    let flags: Vec<(u32, bool, usize)> = link.sent.iter().map(|s| (s.channel, s.no_nagle, s.data.len())).collect();
    assert_eq!(
        flags,
        [
            (0, true, 8 + 5),
            (1, false, 8 + MAX_FRAGMENT_PAYLOAD),
            (1, false, 8 + MAX_FRAGMENT_PAYLOAD),
            (1, false, 8 + 5),
        ]
    );
    let (control, buffers) = link.take_received_by(ALICE);
    assert!(control.is_empty());
    assert_eq!(buffers, [b"small".to_vec(), big]);
}

#[test]
fn send_rejects_bad_arguments() {
    let (mut host, _link) = connected(ALICE);
    assert!(!host.send(2, 0, b"x".to_vec()), "unknown peer");
    assert!(!host.send(1, 8, b"x".to_vec()), "not a data channel");
    assert!(!host.send(1, 15, b"x".to_vec()), "control channel");
    assert!(!host.send(1, 0, Vec::new()), "empty buffer");
    assert!(!host.send(1, 0, vec![0; frame::MAX_BUFFER_SIZE + 1]), "too large");
}

#[test]
fn back_pressure_pauses_and_resumes_without_reordering() {
    let (mut host, mut link) = connected(ALICE);
    let big: Vec<u8> = (0..MAX_FRAGMENT_PAYLOAD * 3).map(|i| (i % 239) as u8).collect();
    host.send(1, 0, big.clone());
    host.send(1, 0, b"after".to_vec());
    link.send_budget = Some(2);
    host.poll(&mut link, 1);
    assert_eq!(link.sent.len(), 2);
    assert!(events(&mut host).is_empty(), "busy is not an error");
    link.send_budget = Some(1);
    host.poll(&mut link, 2);
    link.send_budget = None;
    host.poll(&mut link, 3);
    let (_, buffers) = link.take_received_by(ALICE);
    assert_eq!(buffers, [big, b"after".to_vec()]);
}

#[test]
fn failed_send_drops_the_connection() {
    let (mut host, mut link) = connected(ALICE);
    host.send(1, 0, b"x".to_vec());
    link.fail_sends = true;
    host.poll(&mut link, 1);
    assert_eq!(events(&mut host), [gone(1, SendFailed)]);
    assert_eq!(link.closed, [ALICE]);
    assert_eq!(host.connection_count(), 0);
}

#[test]
fn client_disconnect_closes_the_session() {
    let (mut host, mut link) = connected(ALICE);
    link.deliver(ALICE, CONTROL_CHANNEL, &[control::DISCONNECT]);
    host.poll(&mut link, 1);
    assert_eq!(events(&mut host), [gone(1, ClientLeft)]);
    assert_eq!(link.closed, [ALICE]);
    // A later connect from the same account gets a fresh peer id.
    link.deliver(ALICE, CONTROL_CHANNEL, &[control::CONNECT]);
    host.poll(&mut link, 2);
    assert_eq!(events(&mut host), [Event::Connected { peer_id: 2, account: ALICE }]);
}

#[test]
fn silence_times_out_after_a_minute_and_keepalives_prevent_it() {
    let (mut host, mut link) = connected(ALICE);
    link.deliver(BOB, CONTROL_CHANNEL, &[control::CONNECT]);
    host.poll(&mut link, 0);
    events(&mut host);
    for t in (10_000..=120_000).step_by(10_000) {
        link.deliver(BOB, CONTROL_CHANNEL, &[control::KEEPALIVE]);
        host.poll(&mut link, t);
        let ev = events(&mut host);
        if t <= 60_000 {
            assert!(ev.is_empty(), "t={t}");
        } else if t == 70_000 {
            assert_eq!(ev, [gone(1, Timeout)]);
        }
    }
    assert_eq!(host.account(2), Some(BOB));
    assert_eq!(link.closed, [ALICE]);
}

#[test]
fn any_data_refreshes_the_activity_timer() {
    let (mut host, mut link) = connected(ALICE);
    link.deliver_buffer(ALICE, 2, b"x");
    host.poll(&mut link, 50_000);
    events(&mut host);
    host.poll(&mut link, 100_000);
    assert!(events(&mut host).is_empty());
    host.poll(&mut link, 110_001);
    assert_eq!(events(&mut host), [gone(1, Timeout)]);
}

#[test]
fn kick_notifies_discards_queue_and_closes_after_the_linger() {
    let (mut host, mut link) = connected(ALICE);
    host.send(1, 0, b"never sent".to_vec());
    host.kick(&mut link, 1, 100);
    assert!(!host.send(1, 0, b"x".to_vec()), "closing peers take no more data");
    host.poll(&mut link, 500);
    assert!(events(&mut host).is_empty());
    let (control, buffers) = link.take_received_by(ALICE);
    assert_eq!(control, [control::DISCONNECT]);
    assert!(buffers.is_empty());
    assert!(link.closed.is_empty());
    host.poll(&mut link, 1_101);
    assert_eq!(events(&mut host), [gone(1, Kicked)]);
    assert_eq!(link.closed, [ALICE]);
}

#[test]
fn kick_after_flush_delivers_the_queue_first() {
    let (mut host, mut link) = connected(ALICE);
    host.send(1, 0, b"goodbye".to_vec());
    host.kick_after_flush(1);
    link.send_budget = Some(0);
    host.poll(&mut link, 1);
    assert!(link.sent.is_empty(), "still waiting for the platform");
    link.send_budget = None;
    host.poll(&mut link, 2);
    host.poll(&mut link, 3);
    let (control, buffers) = link.take_received_by(ALICE);
    assert_eq!(buffers, [b"goodbye".to_vec()]);
    assert_eq!(control, [control::DISCONNECT]);
    host.poll(&mut link, 1_010);
    assert_eq!(events(&mut host), [gone(1, Kicked)]);
}

#[test]
fn dead_platform_session_is_noticed_and_ping_is_reported() {
    let (mut host, mut link) = connected(ALICE);
    link.ping_ms = Some(42);
    host.poll(&mut link, 500);
    assert!(events(&mut host).is_empty(), "status is checked once a second");
    host.poll(&mut link, 1_001);
    assert_eq!(events(&mut host), [Event::Ping { peer_id: 1, ping_ms: 42 }]);
    link.dead.push(ALICE);
    host.poll(&mut link, 2_002);
    assert_eq!(events(&mut host), [gone(1, SessionLost)]);
}

#[test]
fn oversized_send_queue_gets_the_peer_kicked() {
    let mut host = Host::new(HostConfig { max_queued_bytes: 100, ..HostConfig::default() });
    let mut link = MemoryLink::new();
    link.deliver(ALICE, CONTROL_CHANNEL, &[control::CONNECT]);
    host.poll(&mut link, 0);
    events(&mut host);
    link.take_sent();
    link.send_budget = Some(0); // platform accepts nothing
    assert!(host.send(1, 0, vec![1; 101]));
    host.poll(&mut link, 1);
    // The peer is now closing: no more data is accepted and its queue is gone.
    assert!(!host.send(1, 0, b"x".to_vec()));
    link.send_budget = None;
    host.poll(&mut link, 2);
    assert!(link.take_received_by(ALICE).1.is_empty());
    host.poll(&mut link, 1_100);
    assert_eq!(events(&mut host), [gone(1, Kicked)]);
}

#[test]
fn kick_all_disconnects_everyone() {
    let (mut host, mut link) = connected(ALICE);
    link.deliver(BOB, CONTROL_CHANNEL, &[control::CONNECT]);
    host.poll(&mut link, 0);
    events(&mut host);
    link.take_sent();
    host.kick_all(&mut link, 10);
    host.poll(&mut link, 2_000);
    let mut ev = events(&mut host);
    ev.sort_by_key(|e| match e {
        Event::Disconnected { peer_id, .. } => *peer_id,
        _ => 0,
    });
    assert_eq!(ev, [gone(1, Kicked), gone(2, Kicked)]);
    assert_eq!(host.connection_count(), 0);
}

/// How long, in steps of a Steam-paced link, the small buffers sent on
/// channel 0 one a step wait while a vehicle's data of `bulk` bytes goes out
/// on `bulk_channel`; and the step at which the vehicle's data is complete.
fn waits_behind(bulk: usize, bulk_channel: u32) -> (u64, u64) {
    let mut host = Host::default();
    let mut link = sw_net::memory::PacedLink::steam();
    link.inner.deliver(ALICE, CONTROL_CHANNEL, &[control::CONNECT]);
    host.poll(&mut link, 0);
    assert_eq!(events(&mut host), [Event::Connected { peer_id: 1, account: ALICE }]);
    let (mut longest, mut complete) = (0, None);
    for step in 0..3000u64 {
        // The tick's update first, then (once) the vehicle's data, as the
        // original queues them.
        let mut update = vec![0u8; 120];
        update[..8].copy_from_slice(&step.to_le_bytes());
        assert!(host.send(1, 0, update));
        if step == 10 {
            assert!(host.send(1, bulk_channel, vec![0xAB; bulk]));
        }
        host.update(&mut link, step * 16);
        link.step();
        for b in link.take_received_by(ALICE) {
            if b.len() == bulk {
                complete = Some(step);
            } else {
                let made = u64::from_le_bytes(b[..8].try_into().unwrap());
                longest = longest.max(step - made);
            }
        }
        if complete.is_some_and(|c| step > c + 200) {
            break;
        }
    }
    (longest, complete.expect("the vehicle's data arrives"))
}

/// The vehicle's data on a channel of its own (the original's channel 1)
/// holds the updates back by one buffer of Steam's at most: channel 0 is
/// handed to the platform first each time (`sub_1400DBAA0`), so updates slip
/// in between the fragments. Sent on channel 0 behind the updates, the same
/// data holds every update back until all of it has gone - for the 1.54 MB
/// of a ferry of 40 000 components almost six seconds.
#[test]
fn a_vehicles_data_on_its_own_channel_holds_the_updates_back_by_one_buffer_at_most() {
    let ferry = 550_194 + 989_318 + 26;
    let link = sw_net::memory::PacedLink::steam();
    let one_buffer = (link.buffer / link.per_step) as u64 + 2;
    let (longest, complete) = waits_behind(ferry, 1);
    assert!(longest <= one_buffer, "updates waited {longest} steps, a buffer of Steam's is {one_buffer}");
    let whole = (ferry / link.per_step) as u64;
    assert!(complete >= 10 + whole && complete <= 10 + whole + 30, "{complete} against {}", 10 + whole);
    let (longest_behind, _) = waits_behind(ferry, 0);
    // (Its last bytes share the step with the next update.)
    assert!(longest_behind + 5 >= whole && longest_behind > 2 * one_buffer, "{longest_behind} against {whole}");
}
