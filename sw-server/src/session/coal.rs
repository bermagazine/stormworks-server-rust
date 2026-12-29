//! Pieces of coal and ore thrown into the world: request 96 `spawn_coal`
//! (`raw24@16` where, `raw12@40` how fast, `u32@52` which kind; case 96 of
//! the request switch, 0x14069FA37) **[D]**. The original makes an object
//! of type 65 (`sub_140452C00(objects, transform, 0x41)`) carrying item 28
//! (`sub_14014EA70`) whose `uses` is the kind, turned at random about all
//! three axes (`sub_1400C7DF0(-pi, pi)` three times, `sub_1400C9F60`),
//! lying for 14400 ticks (kinds 3, 6 to 12, 80) or 3600
//! (`sub_14014F190`, object+0x428), moving as thrown when it has a physics
//! body, and tells the peers that are not the host with event 77
//! `add_object` (`sub_140452CA0`). `reference/notes/steam.md` 2.

use std::sync::atomic::{AtomicU32, Ordering};

use super::*;
use sw_proto::object::Item;

/// The item a piece is.
pub const PIECE: u32 = 28;

/// How long a piece of a kind lies before it is gone (`sub_14014F190`).
pub fn lifespan(kind: u32) -> i32 {
    match kind {
        3 | 6..=12 | 80 => 14400,
        _ => 3600,
    }
}

/// The state of the server's `rand` for the pieces' turning: MSVC's
/// recurrence, from its first seed. The original shares one `rand` with
/// everything else it draws, so the angles are not those it would draw
/// (UNVERIFIED and not to be: they are random there too).
static RAND: AtomicU32 = AtomicU32::new(1);

fn rand() -> u32 {
    let mut state = RAND.load(Ordering::Relaxed);
    state = state.wrapping_mul(214_013).wrapping_add(2_531_011);
    RAND.store(state, Ordering::Relaxed);
    (state >> 16) & 0x7FFF
}

/// `sub_1400C7DF0(low, high)`.
fn between(low: f32, high: f32) -> f32 {
    ((rand() as f32 / 32767.0) * (high - low)) + low
}

/// A transform at `at`, turned by three angles (`sub_1400C9F60(a, b, c)`,
/// its rows placed as `sub_1400CC770` places them).
pub fn turned(at: [f64; 3], a: f32, b: f32, c: f32) -> [f64; 16] {
    let (ca, cb, cc, sa, sb, sc) = (a.cos(), b.cos(), c.cos(), a.sin(), b.sin(), c.sin());
    let r = [
        cc * cb,
        sc * cb,
        -sb,
        ((sa * cc) * sb) - (sc * ca),
        ((sc * sa) * sb) + (cc * ca),
        sa * cb,
        ((cc * ca) * sb) + (sc * sa),
        ((sc * ca) * sb) - (sa * cc),
        cb * ca,
    ];
    let mut m = [0.0f64; 16];
    for row in 0..3 {
        for col in 0..3 {
            m[row * 4 + col] = f64::from(r[row * 3 + col]);
        }
    }
    m[12..15].copy_from_slice(&at);
    m[15] = 1.0;
    m
}

impl Sessions {
    /// `load_coal` (request 85, passed on as event 36 to everybody): what
    /// the event's apply does to the server's copy (`sub_1405F4160`) -
    /// a piece or a fish put into, or taken out of, the network of the
    /// firebox, hopper or duct in that cell (`sw_core::steam::Steam::load`),
    /// and the sender's slot set to what the hand holds afterwards, or to
    /// the item the request names when nothing happened. The body: the
    /// vehicle, the body, the cell, the slot, the item in hand, whether it
    /// takes out.
    pub(super) fn load_coal(&mut self, index: usize, body: &[u8]) {
        let w = |at: usize| body.get(at..at + 4).map(|b| u32::from_le_bytes(b.try_into().expect("4 bytes")));
        let (Some(vehicle_id), Some(body_index), Some(x), Some(y), Some(z), Some(slot)) = (w(0), w(4), w(8), w(12), w(16), w(20)) else { return };
        let (Some(claimed), Some(&unload)) = (body.get(24..46).and_then(sw_core::item::Item::read), body.get(46)) else { return };
        if self.peers[index].character.is_none() {
            return;
        }
        let cell = [x as i32, y as i32, z as i32];
        let logic = self.world.as_mut().and_then(|w| w.spawned_mut().iter_mut().find(|v| v.id == vehicle_id)).and_then(|v| v.logic.as_mut());
        let Some(done) = logic.and_then(|l| l.load_coal(body_index, cell, claimed.item as u32, claimed.uses as u32, unload != 0)) else { return };
        let hand = match done {
            Some((item, uses)) => Item { item, uses, ..Item::EMPTY },
            None => crate::character::from_core(claimed),
        };
        if let Some(character) = self.peers[index].character.as_mut() {
            crate::character::set_slot(character, slot, hand);
        }
        let label = self.peers[index].label();
        let what = match (done, unload != 0) {
            (None, _) => "could not use",
            (Some(_), true) => "took a piece out of",
            (Some(_), false) => "put a piece into",
        };
        self.info(format!("{label} {what} the coal of vehicle {vehicle_id} (body {body_index}, cell {cell:?})"));
    }

    /// What the vehicles' steam parts asked of the world in this tick
    /// (`sw_core::steam::Request`): the original queues them on its own
    /// request queue (`a23+832`) and handles them as the host's requests,
    /// so a funnel's piece is request 96 here as a player's is, and its
    /// fish request 39, passed on to everybody as event 104; its splash is
    /// event 162 `play_sfx` to every peer (serializer `sub_140157730`: u32
    /// sound, three f64 of place, five f32), the sound `136 + rand() % 3`
    /// and the pitch `rand(0.8, 1.0)` drawn for each peer.
    pub(super) fn steam_requests(&mut self) {
        let Some(world) = self.world.as_mut() else { return };
        let requests: Vec<sw_core::steam::Request> =
            world.spawned_mut().iter_mut().filter_map(|v| v.logic.as_mut()).flat_map(|l| l.take_steam_requests()).collect();
        for request in requests {
            match request {
                sw_core::steam::Request::Coal { at, velocity, kind } => {
                    let mut body: Vec<u8> = at.iter().flat_map(|v| v.to_le_bytes()).collect();
                    body.extend(velocity.iter().flat_map(|v| v.to_le_bytes()));
                    body.extend(kind.to_le_bytes());
                    self.spawn_coal(&body);
                }
                sw_core::steam::Request::Fish { fish, at, velocity } => {
                    let mut body: Vec<u8> = [fish, 3].iter().flat_map(|v| v.to_le_bytes()).collect();
                    body.extend(at.iter().flat_map(|v| v.to_le_bytes()));
                    body.extend(velocity.iter().flat_map(|v| v.to_le_bytes()));
                    body.extend(1.0f32.to_le_bytes());
                    if let Some((item, _)) = crate::relay::event(39, 0, None, &body) {
                        for p in self.peers.iter_mut().filter(|p| p.state == PeerState::Loaded && p.update_at.is_some()) {
                            p.events.push(item.clone());
                        }
                    }
                }
                sw_core::steam::Request::Splash { at } => {
                    for p in self.peers.iter_mut().filter(|p| p.state == PeerState::Loaded && p.update_at.is_some()) {
                        let sound = 136 + rand() % 3;
                        let pitch = between(0.8, 1.0);
                        let mut body: Vec<u8> = sound.to_le_bytes().to_vec();
                        body.extend(at.iter().flat_map(|v| v.to_le_bytes()));
                        for v in [2.0f32, 15.0, 1.0, pitch, 0.5] {
                            body.extend(v.to_le_bytes());
                        }
                        p.events.push(sw_proto::PoolItem { type_id: 162, body });
                    }
                }
            }
        }
    }

    /// The hoppers take in the pieces that lie in their intake boxes
    /// (`crate::physics::Physics::hopper_intake`): the pieces are the loose
    /// objects that carry item 28 (the original's list of coal objects;
    /// UNVERIFIED that an item 28 a player dropped is in it as a thrown
    /// piece is). A piece taken leaves the world (event 79); the hopper's
    /// new count goes to everybody (event 29).
    pub(super) fn hopper_intake(&mut self) {
        let (Some(physics), Some(world)) = (self.physics.as_mut(), self.world.as_mut()) else { return };
        let pieces: Vec<crate::physics::LoosePiece> = self
            .loose
            .iter()
            .filter_map(|o| match &o.body {
                Body::Item(item) if item.item == PIECE => Some(crate::physics::LoosePiece { id: o.id as u32, at: o.position(), kind: item.uses }),
                _ => None,
            })
            .collect();
        let (taken, told) = physics.hopper_intake(world.spawned_mut(), &pieces);
        if taken.is_empty() {
            return;
        }
        self.loose.retain(|o| !taken.contains(&(o.id as u32)));
        for object_id in taken {
            self.tell_everyone(&Event::RemoveObject { object_id });
        }
        for event in &told {
            self.tell_everyone(event);
        }
    }

    /// `spawn_coal`: a piece lies in the world and everybody is told.
    pub(super) fn spawn_coal(&mut self, body: &[u8]) {
        let (Some(at), Some(speed), Some(kind)) = (body.get(0..24), body.get(24..36), body.get(36..40)) else { return };
        let at: [f64; 3] = std::array::from_fn(|i| f64::from_le_bytes(at[i * 8..i * 8 + 8].try_into().expect("8 bytes")));
        if !crate::physics::placeable(at) {
            return;
        }
        let velocity: [f32; 3] = std::array::from_fn(|i| f32::from_le_bytes(speed[i * 4..i * 4 + 4].try_into().expect("4 bytes")));
        if !crate::physics::throwable(velocity) {
            return;
        }
        let kind = u32::from_le_bytes(kind.try_into().expect("4 bytes"));
        let Some(world) = self.world.as_mut() else { return };
        let pi = std::f32::consts::PI;
        let (first, second, third) = (between(-pi, pi), between(-pi, pi), between(-pi, pi));
        let transform = turned(at, third, second, first);
        let item = Item { item: PIECE, uses: kind, ..Item::EMPTY };
        // The three angles are drawn in this order and handed over the
        // other way round (case 96, 0x14069FA67..0x14069FAAD: xmm7 = -pi,
        // xmm6 = pi from 0x140699128). The velocity goes to `obj+0x510`
        // and the body only when the object has a physics body after it is
        // added (0x14069FBAD..0x14069FC52); here it is always set. Out of
        // everyone's reach it is gone (`+5`, v1.15.33 `sub_1406EF370`).
        let object = Object { lifespan: lifespan(kind), is_discard: true, movable_velocity: velocity, ..Object::new(world.new_object_id(), Body::Item(item), transform) };
        match object.encode() {
            Ok(data) => self.tell_everyone(&Event::AddObject { object_id: object.id as u32, data }),
            Err(e) => self.warn(format!("could not encode a piece of coal: {e}")),
        }
        self.loose.push(object);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::handshake::tests::{good_handshake, AnyTicket};
    use sw_proto::{ClientRequest, Requests};

    fn tick(s: &mut Sessions, cfg: &ServerConfig, peer: PeerId, account: u64, msgs: &[Message]) -> Vec<Outgoing> {
        let now = (s.network_tick() as u64 + 1) * 16;
        s.begin_tick(now, 16);
        let mut out = if msgs.is_empty() { Vec::new() } else { s.handle_packet(cfg, &AnyTicket, peer, account, &sw_proto::encode(msgs).unwrap()) };
        out.extend(s.end_tick());
        out
    }

    fn added(out: &[Outgoing], peer: PeerId) -> Vec<Object> {
        let o = out.iter().find(|o| o.peer_id == peer).unwrap();
        let Some(Message::Update(u)) = o.messages.iter().find(|m| matches!(m, Message::Update(_))) else { panic!() };
        let Pool::Items(items) = &u.events else { panic!() };
        items
            .iter()
            .filter_map(|i| match Event::decode_body(i.type_id, &mut sw_proto::Reader::new(&i.body)) {
                Some(Event::AddObject { data, .. }) => Object::decode(&data),
                _ => None,
            })
            .collect()
    }

    #[test]
    fn a_thrown_piece_of_coal_lies_where_it_was_thrown() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        tick(&mut s, &cfg, 1, 42, &[Message::Handshake(good_handshake())]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let body: Vec<u8> = [1.0f64, 25.0, 2.0].iter().flat_map(|v| v.to_le_bytes()).chain([0.0f32, 2.0, 0.0].iter().flat_map(|v| v.to_le_bytes())).chain(7u32.to_le_bytes()).collect();
        let ask = Message::Request(ClientRequest { peer_id: 1, requests: Requests { items: vec![Request::Other { type_id: 96, body }], rest: None } });
        let out = tick(&mut s, &cfg, 1, 42, &[ask]);
        let [piece] = &added(&out, 1)[..] else { panic!() };
        assert_eq!((piece.kind(), piece.position(), piece.lifespan, piece.movable_velocity), (65, [1.0, 25.0, 2.0], 14400, [0.0, 2.0, 0.0]));
        assert_eq!(piece.body, Body::Item(Item { item: 28, uses: 7, ..Item::EMPTY }));
        assert!(piece.is_discard);
        // Turned, but still a rotation.
        let m = piece.transform;
        let det = m[0] * (m[5] * m[10] - m[6] * m[9]) - m[1] * (m[4] * m[10] - m[6] * m[8]) + m[2] * (m[4] * m[9] - m[5] * m[8]);
        assert!((det - 1.0).abs() < 1e-5);
        assert_eq!((lifespan(0), lifespan(80)), (3600, 14400));
    }
}
