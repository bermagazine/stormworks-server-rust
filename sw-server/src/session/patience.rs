//! What one client may have the server do.
//!
//! The original handles whatever has come, however much, in one tick, and
//! any request may be repeated thousands of times in a packet of a few
//! kilobytes. So that one client cannot hold the tick up for the others:
//!
//! * its requests have a share of each tick, with a good deal saved up. What
//!   is past that waits, in its order, for the next ticks: nothing is lost,
//!   and nobody who plays notices, for a client's requests take microseconds
//!   and a large join's a few tens of milliseconds;
//! * it is let into the game only so often, for that sends it a world;
//! * a vehicle's document and its state are sent to it a few times a second
//!   at most. A client asks for each once, when it is told of the vehicle;
//!   told of it anew it may ask again.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use sw_core::hash::HashMap;
use sw_proto::{Message, PoolItem};

use super::{Outgoing, PeerId, Sessions};
use crate::config::ServerConfig;
use crate::handshake::TicketVerifier;

/// What an account's requests may take of the ticks: this much saved up,
/// and so much more each tick.
pub(super) const SAVED_UP: Duration = Duration::from_millis(250);
const A_TICK: Duration = Duration::from_millis(4);
/// The most that is held against an account: one thing asked for that is
/// long work (an admin's vehicle from the server's folder) puts its next
/// requests off by three seconds at most.
const HELD_AGAINST: Duration = Duration::from_secs(1);
/// Bytes of packets that wait, past which their sender is disconnected.
const WAITING_MOST: usize = 64 << 20;
/// How often an account may join: so many times at once, then once in so
/// many milliseconds. A handshake from who is in the game is passed over
/// for as long after the last.
const JOINS_AT_ONCE: u64 = 6;
const JOIN_EVERY: u64 = 10_000;
/// How often a client may ask for the same of one vehicle in 60 ticks.
const ANSWERS: u8 = 3;

/// What has come from a client and is not handled yet.
#[derive(Debug, Clone)]
struct Waiting {
    account: u64,
    /// The rest of the packet that was being handled.
    messages: VecDeque<Message>,
    packets: VecDeque<Vec<u8>>,
    bytes: usize,
}

#[derive(Debug, Clone, Default)]
pub(super) struct Patience {
    /// What the accounts' requests took, less what the ticks gave back.
    spent: HashMap<u64, Duration>,
    waiting: HashMap<PeerId, Waiting>,
    /// Connections that are being closed: nothing more of theirs counts.
    closing: Vec<PeerId>,
    /// For each account: until when its joins are paid for.
    pub(super) joins: HashMap<u64, u64>,
    /// Tests: another [`SAVED_UP`] (without it they have no end of it, for
    /// what they see must not depend on how fast the machine is).
    pub(super) saved_up: Option<Duration>,
}

impl Patience {
    fn is_over(&self, account: u64) -> bool {
        let most = self.saved_up.unwrap_or(if cfg!(test) { Duration::MAX } else { SAVED_UP });
        self.spent.get(&account).is_some_and(|spent| *spent >= most)
    }

    pub(super) fn begin_tick(&mut self) {
        self.spent.retain(|_, spent| {
            *spent = spent.saturating_sub(A_TICK);
            !spent.is_zero()
        });
    }

    /// Runs a part of what `account` asked for on its share.
    pub(super) fn took(&mut self, account: u64, since: &mut Instant) -> bool {
        let now = Instant::now();
        let spent = self.spent.entry(account).or_default();
        *spent = (*spent + (now - std::mem::replace(since, now))).min(HELD_AGAINST);
        self.is_over(account)
    }

    pub(super) fn closing(&mut self, peer: PeerId) {
        if !self.closing.contains(&peer) {
            self.closing.push(peer);
        }
    }

    pub(super) fn is_closing(&self, peer: PeerId) -> bool {
        self.closing.contains(&peer)
    }

    /// The connection is another one now, or none.
    pub(super) fn forget(&mut self, peer: PeerId) {
        self.closing.retain(|p| *p != peer);
        self.waiting.remove(&peer);
    }

    /// Whether `account` may join at `now_ms`.
    pub(super) fn may_join(&self, account: u64, now_ms: u64) -> bool {
        self.joins.get(&account).is_none_or(|until| *until <= now_ms + JOIN_EVERY * (JOINS_AT_ONCE - 1))
    }

    pub(super) fn joined(&mut self, account: u64, now_ms: u64) {
        self.joins.retain(|_, until| *until > now_ms);
        let until = self.joins.entry(account).or_insert(now_ms);
        *until = (*until).max(now_ms) + JOIN_EVERY;
    }

    /// Whether who joined at `then_ms` may do so again on the connection.
    pub(super) fn may_rejoin(then_ms: u64, now_ms: u64) -> bool {
        now_ms.saturating_sub(then_ms) >= JOIN_EVERY
    }

    /// Bytes that wait to be handled.
    #[cfg(test)]
    pub(super) fn waiting(&self) -> usize {
        self.waiting.values().map(|w| w.bytes + w.messages.len()).sum()
    }
}

/// The vehicles a client has asked about in these 60 ticks.
#[derive(Debug, Clone, Default, PartialEq)]
pub(super) struct Answers {
    in_ticks: u32,
    given: HashMap<(u32, u32), u8>,
}

impl Answers {
    /// Whether to answer request `type_id` about a vehicle once more.
    pub(super) fn may_give(&mut self, tick: u32, type_id: u32, vehicle: u32) -> bool {
        if self.in_ticks != tick / 60 {
            *self = Answers { in_ticks: tick / 60, given: HashMap::default() };
        }
        let given = self.given.entry((type_id, vehicle)).or_default();
        *given = given.saturating_add(1);
        *given <= ANSWERS
    }

    /// The client is told these: of a vehicle that comes into its world
    /// (event 43) it has to ask.
    pub(super) fn told(&mut self, items: &[PoolItem]) {
        if self.given.is_empty() {
            return;
        }
        for item in items.iter().filter(|item| item.type_id == 43) {
            // Its number, ahead of the map code and six flags.
            let id = item.body.len().checked_sub(14).and_then(|at| item.body[at..].first_chunk());
            if let Some(id) = id.map(|id| u32::from_le_bytes(*id)) {
                self.given.retain(|(_, vehicle), _| *vehicle != id);
            }
        }
    }
}

impl Sessions {
    /// Handles one received packet. Replies to joined peers are queued for the
    /// end of the tick; what is returned are the replies that cannot wait for
    /// that (refusals, and closing the connection of a peer that left).
    pub fn handle_packet(
        &mut self,
        cfg: &ServerConfig,
        verifier: &dyn TicketVerifier,
        peer_id: PeerId,
        account_id: u64,
        data: &[u8],
    ) -> Vec<Outgoing> {
        if self.patience.is_closing(peer_id) {
            return Vec::new();
        }
        self.log.speaks(account_id);
        self.heard(peer_id);
        let mut out = Vec::new();
        if self.patience.waiting.contains_key(&peer_id) || self.patience.is_over(account_id) {
            self.let_wait(peer_id, account_id, data);
        } else {
            let mut since = Instant::now();
            let messages = self.decode_packet(peer_id, data);
            self.patience.took(account_id, &mut since);
            let rest = self.handle_messages(cfg, verifier, peer_id, account_id, messages, &mut out);
            if !rest.is_empty() {
                let waiting = Waiting { account: account_id, messages: rest, packets: VecDeque::new(), bytes: 0 };
                self.patience.waiting.insert(peer_id, waiting);
            }
        }
        self.log.silent();
        out
    }

    fn let_wait(&mut self, peer_id: PeerId, account: u64, data: &[u8]) {
        let new = || Waiting { account, messages: VecDeque::new(), packets: VecDeque::new(), bytes: 0 };
        let waiting = self.patience.waiting.entry(peer_id).or_insert_with(new);
        waiting.bytes += data.len();
        waiting.packets.push_back(data.to_vec());
        let bytes = waiting.bytes;
        if bytes > WAITING_MOST {
            let text = format!("{}: disconnected, it sends more than can be handled ({bytes} bytes wait)", self.who(peer_id));
            self.patience.waiting.remove(&peer_id);
            self.patience.closing(peer_id);
            self.kicks.push(peer_id);
            self.warn(text);
        }
    }

    /// Goes on with what waits from the ticks before; called ahead of what
    /// has come since.
    pub fn handle_waiting(&mut self, cfg: &ServerConfig, verifier: &dyn TicketVerifier) -> Vec<Outgoing> {
        let mut out = Vec::new();
        let mut peers: Vec<PeerId> = self.patience.waiting.keys().copied().collect();
        peers.sort_unstable();
        for peer_id in peers {
            let Some(mut waiting) = self.patience.waiting.remove(&peer_id) else { continue };
            let account = waiting.account;
            self.log.speaks(account);
            while !self.patience.is_closing(peer_id) {
                if self.patience.is_over(account) {
                    self.patience.waiting.insert(peer_id, waiting);
                    break;
                }
                let mut messages = std::mem::take(&mut waiting.messages);
                if messages.is_empty() {
                    let Some(data) = waiting.packets.pop_front() else { break };
                    waiting.bytes -= data.len();
                    let mut since = Instant::now();
                    messages = self.decode_packet(peer_id, &data);
                    self.patience.took(account, &mut since);
                }
                waiting.messages = self.handle_messages(cfg, verifier, peer_id, account, messages, &mut out);
            }
            self.log.silent();
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::{in_world, named, raft, request, texts, tick, two_in_the_world};
    use super::*;
    use crate::handshake::tests::AnyTicket;
    use crate::session::PeerState;
    use sw_proto::{Event, FailReason, Request};

    fn chat(text: String) -> Request {
        Request::SendChatMessage { text: text.into_bytes() }
    }

    fn said(out: &[Outgoing], peer: PeerId) -> Vec<String> {
        let items = super::super::tests::items_to(out, peer);
        let events = items.iter().filter_map(|i| Event::decode_body(i.type_id, &mut sw_proto::Reader::new(&i.body)));
        events.filter_map(|e| if let Event::ChatMessage { text, .. } = e { Some(String::from_utf8(text).unwrap()) } else { None }).collect()
    }

    /// 80 kB of requests after a name of 8 kB made a gigabyte of lines.
    #[test]
    fn a_long_name_does_not_fill_the_log() {
        let cfg = ServerConfig::default();
        let mut s = in_world();
        let name = "\u{7f}".repeat(8191);
        tick(&mut s, &cfg, 1, 42, &[named(&name)]);
        tick(&mut s, &cfg, 1, 42, &[request(1, vec![Request::UseWardrobe; 2000])]);
        assert_eq!(s.peers()[0].name, name.as_bytes());
        let log = s.take_log();
        let bytes: usize = log.iter().map(|e| e.text.len()).sum();
        assert!((50..=200).contains(&log.len()) && bytes < 50_000, "{} lines of {bytes} bytes", log.len());
        // Another's are written, and how many were left out is told.
        tick(&mut s, &cfg, 2, 43, &[named("bob")]);
        assert_eq!(s.take_log().len(), 1);
        s.begin_tick(20_000, 16);
        let told = texts(&mut s);
        assert!(told.len() == 1 && told[0].starts_with("WARN account 42: ") && told[0].ends_with(" more line(s) left out"), "{told:?}");
    }

    /// The original passes over the handshake of who is in the game; here it
    /// begins his session anew, but not as often as he likes: a thousand in
    /// a packet cost ten seconds.
    #[test]
    fn a_player_does_not_join_again_and_again() {
        let cfg = ServerConfig::default();
        let mut s = in_world();
        let packet = sw_proto::encode(&vec![[named("ann"), Message::SetLoaded]; 100].concat()).unwrap();
        s.begin_tick(1000, 16);
        assert!(s.handle_packet(&cfg, &AnyTicket, 1, 42, &packet).is_empty());
        let count = |out: &[Outgoing]| out.iter().flat_map(|o| &o.messages).filter(|m| matches!(m, Message::ServerHandshake(_))).count();
        assert_eq!((count(&s.end_tick()), s.peers()[0].state), (1, PeerState::Loaded));
        for (now, joins) in [(5000, 0), (11_000, 1), (12_000, 0), (21_000, 1)] {
            s.begin_tick(now, 16);
            assert!(s.handle_packet(&cfg, &AnyTicket, 1, 42, &packet).is_empty());
            assert_eq!((count(&s.end_tick()), s.peers().len()), (joins, 1), "at {now}");
        }
    }

    /// Nor by leaving in between, on one connection or on new ones.
    #[test]
    fn a_player_does_not_leave_and_join_without_end() {
        let cfg = ServerConfig::default();
        let mut s = in_world();
        let packet = sw_proto::encode(&vec![[named("ann"), Message::Disconnect]; 10].concat()).unwrap();
        let mut joined = 0;
        let mut connect = |s: &mut Sessions, id: PeerId| {
            s.connection_opened(id, 42);
            let before = s.take_log().len();
            assert_eq!(before, 0);
            let out: Vec<Outgoing> = (0..3).flat_map(|_| s.handle_packet(&cfg, &AnyTicket, id, 42, &packet)).collect();
            assert!(out.len() == 1 && out[0].close, "closed once");
            let was_in = texts(s).iter().any(|line| line.contains("\"ann\" joined"));
            joined += usize::from(was_in);
            if !was_in {
                let [Message::FailHandshake(f)] = &out[0].messages[..] else { panic!("{:?}", out[0].messages) };
                assert_eq!(f.reason, FailReason::AlreadyConnected as u32);
            }
            s.connection_closed(id, &AnyTicket, sw_net::DisconnectReason::Kicked);
            s.take_log();
            joined
        };
        s.begin_tick(1000, 16);
        assert_eq!((1..=20).map(|id| connect(&mut s, id)).last(), Some(6));
        s.end_tick();
        s.begin_tick(11_000, 16);
        assert_eq!((21..=40).map(|id| connect(&mut s, id)).last(), Some(7));
    }

    /// What a client asks past its share of a tick is done in the next ones,
    /// all of it and in its order, and nobody else waits for it.
    #[test]
    fn what_is_too_much_for_a_tick_waits_for_the_next() {
        let (mut s, cfg) = two_in_the_world();
        s.patience.saved_up = Some(Duration::from_nanos(1));
        let lines = |from: usize| request(1, (from..from + 50).map(|k| chat(format!("{k}"))).collect());
        let packet = sw_proto::encode(&[lines(0), lines(50)]).unwrap();
        let (mut heard, mut ticks) = (Vec::new(), 0);
        while ticks < 1000 && heard.len() < 151 {
            s.begin_tick((s.network_tick() as u64 + 1) * 16, 16);
            assert!(s.handle_waiting(&cfg, &AnyTicket).is_empty());
            if ticks == 0 {
                assert!(s.handle_packet(&cfg, &AnyTicket, 1, 42, &packet).is_empty());
                assert!(s.handle_packet(&cfg, &AnyTicket, 1, 42, &sw_proto::encode(&[lines(100)]).unwrap()).is_empty());
                s.handle_packet(&cfg, &AnyTicket, 2, 43, &sw_proto::encode(&[request(2, vec![chat("me".into())])]).unwrap());
                assert!(s.patience.waiting() > 0);
            }
            let out = said(&s.end_tick(), 2);
            if ticks == 0 {
                assert!(out.contains(&"me".to_owned()) && out.len() < 10, "{out:?}");
            }
            heard.extend(out);
            ticks += 1;
        }
        heard.retain(|line| line != "me");
        assert_eq!(heard, (0..150).map(|k| k.to_string()).collect::<Vec<_>>());
        assert_eq!(s.patience.waiting(), 0);

        // Who leaves takes it along.
        s.begin_tick(1_000_000, 16);
        s.handle_packet(&cfg, &AnyTicket, 1, 42, &packet);
        assert!(s.patience.waiting() > 0);
        s.connection_closed(1, &AnyTicket, sw_net::DisconnectReason::ClientLeft);
        assert_eq!(s.patience.waiting(), 0);
        assert!(s.handle_waiting(&cfg, &AnyTicket).is_empty() && said(&s.end_tick(), 2).len() < 10);
    }

    /// One long piece of work does not keep its sender waiting for long.
    #[test]
    fn a_long_request_is_forgiven_soon() {
        let mut patience = Patience { saved_up: Some(SAVED_UP), ..Patience::default() };
        assert!(patience.took(42, &mut (Instant::now() - Duration::from_secs(60))));
        assert!(!patience.is_over(43));
        let ticks = (1..).find(|_| {
            patience.begin_tick();
            !patience.is_over(42)
        });
        assert_eq!(ticks, Some(188));
    }

    /// Who sends more than can ever be done is disconnected before it fills
    /// the memory.
    #[test]
    fn what_waits_has_an_end() {
        let (mut s, cfg) = two_in_the_world();
        s.patience.saved_up = Some(Duration::from_nanos(1));
        s.begin_tick(10_000, 16);
        let first = sw_proto::encode(&[request(1, vec![chat("a".into()), chat("b".into())])]).unwrap();
        s.handle_packet(&cfg, &AnyTicket, 1, 42, &first);
        let much = vec![0; 16 << 20];
        for sent in 1..=6 {
            s.handle_packet(&cfg, &AnyTicket, 1, 42, &much);
            assert_eq!(s.kicks.len(), usize::from(sent > 4), "{sent}");
        }
        assert_eq!((s.take_kicks(), s.patience.waiting()), (vec![1], 0));
    }

    /// Each answer to requests 27 and 41 is a vehicle's document or state:
    /// 8 kB of requests were answered with 18 MB.
    #[test]
    fn a_vehicle_is_sent_a_few_times_a_second_at_most() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample_with_contents());
        tick(&mut s, &cfg, 1, 42, &[named("ann")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let ask = |times: usize, one: Request| request(1, vec![one; times]);
        let state = Event::SetInitialVehicleState { vehicle_id: 7, delta: Vec::new() }.to_item().unwrap().type_id;
        for second in 1..=2 {
            while s.network_tick() % 60 != 5 {
                tick(&mut s, &cfg, 1, 42, &[]);
            }
            let out: Vec<Outgoing> = (0..2)
                .flat_map(|_| tick(&mut s, &cfg, 1, 42, &[ask(100, Request::GetVehicleData { vehicle_id: 7 }), ask(100, Request::GetVehicleState { vehicle_id: 7 })]))
                .collect();
            let documents = out.iter().flat_map(|o| &o.bulk).filter(|m| matches!(m, Message::SetVehicleData(d) if d.vehicle_id == 7)).count();
            let states = super::super::tests::items_to(&out, 1).iter().filter(|i| i.type_id == state).count();
            assert_eq!((documents, states), (3, 3), "{second}");
        }
        // Loaded again meanwhile, it is asked for again.
        let added = Event::AddVehicle(sw_proto::world::AddVehicle { vehicle_id: 7, ..Default::default() });
        s.begin_tick((s.network_tick() as u64 + 1) * 16, 16);
        s.tell_everyone(&added);
        s.end_tick();
        let out = tick(&mut s, &cfg, 1, 42, &[ask(1, Request::GetVehicleData { vehicle_id: 7 })]);
        assert_eq!(out[0].bulk.len(), 1);
    }

    /// Once every island is the players', request 26 has nothing to do: a
    /// thousand of them in 4 kB cost two seconds.
    #[test]
    fn unlocking_every_island_again_does_nothing() {
        let (mut s, cfg) = two_in_the_world();
        s.world.as_mut().unwrap().set_settings(&cfg.game_settings(0)).unwrap();
        s.purchasable = [(1, 2), (3, 4)].into_iter().collect();
        let all = Request::Other { type_id: 26, body: Vec::new() };
        let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![all.clone(); 50])]);
        assert_eq!(super::super::tests::items_to(&out, 1).iter().filter(|i| i.type_id == 74).count(), 2);
        assert!(s.world().unwrap().settings().unwrap().unlock_all_islands && s.owned.len() == 2);
        assert_eq!(texts(&mut s), ["INFO peer 1 \"alice\" unlocked every island: 2 tile(s) more are the players'"]);
        // One more for sale is work again.
        s.purchasable.insert((5, 6));
        tick(&mut s, &cfg, 1, 42, &[request(1, vec![all; 50])]);
        assert_eq!((texts(&mut s).len(), s.owned.len()), (1, 3));
    }

    /// A player has so many vehicles read at a time; more he is told of.
    #[test]
    fn a_player_does_not_have_vehicles_read_without_end() {
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(super::super::tests::definitions());
        s.prepare_off_tick(1).unwrap();
        let spawn = Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle { blob_90: sw_proto::pack::pack(&raft()), str_c0: b"Raft".to_vec(), ..Default::default() });
        let out = tick(&mut s, &cfg, 2, 43, &vec![spawn.clone(); 40]);
        let refused = |out: &[Outgoing]| said(out, 2).iter().filter(|line| line.contains("are still being read")).count();
        let first = refused(&out);
        s.wait_for_prepared();
        tick(&mut s, &cfg, 1, 42, &[]);
        assert_eq!((first, s.world().unwrap().records().count()), (8, 32));
        assert_eq!(refused(&tick(&mut s, &cfg, 2, 43, &[spawn])), 0);
        s.wait_for_prepared();
    }
}
