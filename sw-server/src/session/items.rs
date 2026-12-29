//! Thrown, launched and placed items (the request handler `sub_140698FF0`,
//! cases 0x57, 0x58, 0x5C, 0x5D, 0x5F; `reference/notes/c2s_requests.md`):
//! flares (87), glowsticks (88), bombs (92, 93) and grenades (95). Each
//! makes an object of the world, which every peer is told of (event 77 to
//! the peers that are not the host's own); a flare may be told as event
//! 147 too. A grenade goes off three seconds after it was thrown (event
//! 156, the object's tick `sub_1404483E0`), a bomb when its owner asks
//! (93) or a blast or round reaches it (`weapons`, event 154). A flare
//! launcher's chaff (object 68) flies half a second and becomes a cloud
//! the radars see (event 118, [`Sessions::chaff_step`]).
//!
//! All of them are to be discarded (`obj+5`, `sub_14049CF80` in each case
//! of v1.15.33 `sub_1406EF370`): out of every player's reach they go for
//! good instead of waiting to be loaded again.
//!
//! Their bodies in the world are `physics::movables`, a bomb's hold on what
//! it is put on `physics::bombs`; a flare burns there and goes when it is
//! over ([`Sessions::flares_step`]).

use sw_core::projectile;
use sw_proto::object::{Body as ObjectBody, Bomb, Item};

use super::*;

/// Objects of the flares a peer launches: plain, then a launcher's flare,
/// its smoke flare, and its chaff (`@65`, the launcher's `flare_type` 4;
/// case 0x57).
pub(super) const FLARE: u32 = 57;
const FLARE_LAUNCHED: u32 = 63;
const FLARE_LAUNCHED_SMOKE: u32 = 62;
const CHAFF: u32 = 68;
/// A chaff object becomes its cloud when it has been alive more than so
/// many ticks (`obj+1060 > 0x1E`, `sub_1404483E0`).
const CHAFF_FLIGHT: i32 = 30;
const GRENADE: u32 = 67;
const GLOWSTICK: u32 = 71;
/// At most so many flares and so many glowsticks; the oldest goes.
const MOST: usize = 32;
/// A glowstick's life (`obj+1064`).
const GLOWSTICK_LIFE: i32 = 108_000;
/// A grenade goes off after so many ticks alive (`obj+1060 > 0xB4`).
const GRENADE_FUSE: i32 = 180;
/// The bomb's item (`sub_14014EA70(.., 31)`).
const BOMB_ITEM: u32 = 31;

/// A transform at `at` whose z axis is along `along` (`sub_1400CA7C0`:
/// the turn about `z x along` by the angle between them, a half turn about
/// y straight back, none straight ahead; `sub_1400CC770` places it).
pub(super) fn facing(at: [f64; 3], along: [f32; 3]) -> [f64; 16] {
    let d = projectile::normalized(along);
    let cos = (d[0] * 0.0 + d[1] * 0.0) + d[2];
    let r: [f32; 9] = if cos.abs() == 1.0 {
        if cos <= 0.0 {
            let (c, s) = (std::f32::consts::PI.cos(), std::f32::consts::PI.sin());
            [c, 0.0, -s, 0.0, 1.0, 0.0, s, 0.0, c]
        } else {
            [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        }
    } else {
        let axis = projectile::normalized([d[2] * 0.0 - d[1], d[0] - d[2] * 0.0, d[1] * 0.0 - d[0] * 0.0]);
        let angle = cos.max(-1.0).min(1.0).acos();
        let (c, s) = (angle.cos(), angle.sin());
        let [x, y, z] = axis;
        let (ox, oy, oz) = (x * (1.0 - c), y * (1.0 - c), z * (1.0 - c));
        [
            ox * x + c,
            ox * y + z * s,
            ox * z - y * s,
            oy * x - z * s,
            oy * y + c,
            oy * z + x * s,
            oz * x + y * s,
            oz * y - x * s,
            oz * z + c,
        ]
    };
    let mut m = [0.0f64; 16];
    for col in 0..3 {
        for row in 0..3 {
            m[col * 4 + row] = f64::from(r[col * 3 + row]);
        }
    }
    m[12..15].copy_from_slice(&at);
    m[15] = 1.0;
    m
}

/// A place of a request; one that is no number, or that nothing can be at,
/// is refused, as in the requests to drop an item (the objects made here
/// get bodies).
fn vec3d(body: &[u8], at: usize) -> Option<[f64; 3]> {
    let b = body.get(at..at + 24)?;
    Some(std::array::from_fn(|i| f64::from_le_bytes(b[i * 8..i * 8 + 8].try_into().expect("8 bytes")))).filter(|v| crate::physics::placeable(*v))
}

fn vec3f(body: &[u8], at: usize) -> Option<[f32; 3]> {
    let b = body.get(at..at + 12)?;
    Some(std::array::from_fn(|i| f32::from_le_bytes(b[i * 4..i * 4 + 4].try_into().expect("4 bytes")))).filter(|v: &[f32; 3]| crate::physics::throwable(*v))
}

fn u32_at(body: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(body.get(at..at + 4)?.try_into().ok()?))
}

/// Whether objects of a type are flares.
pub(super) fn is_flare(kind: u32) -> bool {
    [FLARE, FLARE_LAUNCHED, FLARE_LAUNCHED_SMOKE].contains(&kind)
}

impl Sessions {
    /// An object made by a request: told to every peer, kept.
    pub(super) fn add_loose(&mut self, object: Object) {
        match object.encode() {
            Ok(data) => self.tell_everyone(&Event::AddObject { object_id: object.id as u32, data }),
            Err(e) => self.warn(format!("could not encode an object of type {}: {e}", object.kind())),
        }
        self.fire_loaded(&object);
        self.loose.push(object);
    }

    /// The addons are to be told `onObjectLoad(object_id)`: v1.15.33 queues
    /// it (`sub_14052E810`) for a flare, a glowstick, a bomb, a grenade, a
    /// drill rod and a dropped item as they are made (flare, glowstick,
    /// grenade and dropped item measured), not only for what the streamer
    /// loads. Coal (request 96) has no such call.
    pub(super) fn object_made(&mut self, object_id: u32) {
        self.addon_queue("onObjectLoad", vec![sw_script::addon::Arg::Int(i64::from(object_id))]);
    }

    /// The oldest of the objects of `kinds` goes when there are 32 of them
    /// (`sub_140449360`).
    fn keep_fewer(&mut self, kinds: &[u32]) {
        let of_kind: Vec<usize> = self.loose.iter().enumerate().filter(|(_, o)| kinds.contains(&o.kind())).map(|(i, _)| i).collect();
        if of_kind.len() >= MOST {
            let gone = self.loose.remove(of_kind[0]);
            self.tell_everyone(&Event::RemoveObject { object_id: gone.id as u32 });
        }
    }

    /// Request 87 `launch_flare` (case 0x57): position, velocity, a number,
    /// the colour, then six flags: `@60` from a launcher (told as event
    /// 147 too, and the object is 63, 62 with `@61`, 68 with `@65`; else
    /// 57), smoke `@62`, parachute `@63`, infrared `@64`; state 2.
    pub(super) fn launch_flare(&mut self, body: &[u8]) {
        let (Some(at), Some(velocity), Some(colour), Some(flags)) = (vec3d(body, 0), vec3f(body, 24), u32_at(body, 40), body.get(44..50)) else { return };
        // What everybody is told of its launcher.
        if !u32_at(body, 36).is_some_and(|muzzle| f32::from_bits(muzzle).is_finite()) {
            return;
        }
        self.keep_fewer(&[FLARE, FLARE_LAUNCHED, FLARE_LAUNCHED_SMOKE, CHAFF]);
        let kind = match (flags[0] != 0, flags[5] != 0, flags[1] != 0) {
            (false, _, _) => FLARE,
            (true, true, _) => CHAFF,
            (true, false, true) => FLARE_LAUNCHED_SMOKE,
            (true, false, false) => FLARE_LAUNCHED,
        };
        let Some(world) = self.world.as_mut() else { return };
        let object = Object {
            flare_color: colour.to_le_bytes(),
            flare_smoke: flags[2] != 0,
            flare_parachute: flags[3] != 0,
            flare_infrared: flags[4] != 0,
            flare_state: 2,
            is_discard: true,
            movable_velocity: velocity,
            ..Object::new(world.new_object_id(), ObjectBody::Other(kind), facing(at, velocity))
        };
        let id = object.id as u32;
        self.add_loose(object);
        self.object_made(id);
        if flags[0] != 0 {
            self.tell_everyone_item(&PoolItem { type_id: 146, body: body[..40].to_vec() });
        }
    }

    /// Request 88 `launch_glowstick` (case 0x58): object 71 with the colour,
    /// living 108 000 ticks.
    pub(super) fn launch_glowstick(&mut self, body: &[u8]) {
        let (Some(at), Some(velocity), Some(colour)) = (vec3d(body, 0), vec3f(body, 24), u32_at(body, 36)) else { return };
        self.keep_fewer(&[GLOWSTICK]);
        let Some(world) = self.world.as_mut() else { return };
        let object = Object {
            flare_color: colour.to_le_bytes(),
            is_discard: true,
            lifespan: GLOWSTICK_LIFE,
            movable_velocity: velocity,
            ..Object::new(world.new_object_id(), ObjectBody::Other(GLOWSTICK), facing(at, velocity))
        };
        let id = object.id as u32;
        self.add_loose(object);
        self.object_made(id);
    }

    /// Request 95 `spawn_grenade` (case 0x5F): object 67.
    pub(super) fn spawn_grenade(&mut self, body: &[u8]) {
        let (Some(at), Some(velocity)) = (vec3d(body, 0), vec3f(body, 24)) else { return };
        let Some(world) = self.world.as_mut() else { return };
        let object = Object { is_discard: true, movable_velocity: velocity, ..Object::new(world.new_object_id(), ObjectBody::Other(GRENADE), facing(at, velocity)) };
        let id = object.id as u32;
        self.add_loose(object);
        self.object_made(id);
    }

    /// Request 92 `place_bomb` (case 0x5C): a bomb (object 66, item 31 with
    /// one use) at the request's transform, in the frame of the vehicle's
    /// body when it names one, else of the object it names, else in the
    /// world; it keeps where it was put and its owner, the sender.
    pub(super) fn place_bomb(&mut self, index: usize, body: &[u8]) {
        // On the wire the fields follow each other without padding:
        // vehicle, body, voxel, flag, object, then the 4x4 of `f64`.
        let (Some(vehicle_id), Some(body_id), Some(voxel), Some(&component), Some(target)) = (u32_at(body, 0), u32_at(body, 4), body.get(8..20), body.get(20), u32_at(body, 21)) else { return };
        let Some(m) = body.get(25..153) else { return };
        let local: [f64; 16] = std::array::from_fn(|i| f64::from_le_bytes(m[i * 8..i * 8 + 8].try_into().expect("8 bytes")));
        if !local.iter().all(|v| v.is_finite()) {
            return;
        }
        let voxel: [i32; 3] = std::array::from_fn(|i| i32::from_le_bytes(voxel[i * 4..i * 4 + 4].try_into().expect("4 bytes")));
        let transform = if vehicle_id != u32::MAX && body_id != u32::MAX {
            // The body's rigid; the door's leaf when it is put on one.
            let Some(at) = self.world.as_ref().and_then(|w| crate::physics::bombs::body_index(w.spawned(), vehicle_id, body_id)) else { return };
            let frame = if component == 0 {
                self.body_transform(vehicle_id, at)
            } else {
                self.physics.as_ref().zip(self.world.as_ref()).and_then(|(p, w)| p.door_leaf_frame(w.spawned(), vehicle_id, at, voxel))
            };
            let Some(frame) = frame else { return };
            multiply(&frame, &local)
        } else if target != u32::MAX {
            // The object's rigid body, a character's standing capsule.
            let Some(parent) = self.physics.as_ref().and_then(|p| p.object_frame(target)) else { return };
            multiply(&parent, &local)
        } else {
            local
        };
        if !crate::physics::placeable_as(&transform) {
            return;
        }
        let peer = self.peers[index].peer_id;
        let Some(world) = self.world.as_mut() else { return };
        let item = Item { item: BOMB_ITEM, uses: 1, color: [0xFF; 4], ..Item::EMPTY };
        let bomb = Bomb {
            vehicle_id: vehicle_id as i32,
            body_id: body_id as i32,
            unique_id: target as i32,
            body_offset: [local[12] as f32, local[13] as f32, local[14] as f32],
            component: component != 0,
            component_voxel: voxel,
        };
        let object = Object { is_discard: true, char_network_peer_id: peer, ..Object::new(world.new_object_id(), ObjectBody::Bomb { item, bomb }, transform) };
        let id = object.id as u32;
        self.add_loose(object);
        self.object_made(id);
    }

    /// Request 93 `detonate_bomb` (case 0x5D): every bomb the sender placed
    /// goes off, ten ticks after the one before; the number sent is not
    /// read.
    pub(super) fn detonate_bombs(&mut self, index: usize) {
        let peer = self.peers[index].peer_id;
        let mut delay = 0;
        let ids: Vec<u32> = self.loose.iter().filter(|o| o.kind() == projectile::BOMB && o.char_network_peer_id == peer).map(|o| o.id as u32).collect();
        for id in ids {
            self.projectiles.detonate_bomb(id, peer, delay);
            delay += 10;
        }
    }

    /// The host's tick of the grenades (`sub_1404483E0`): one alive more
    /// than 180 ticks goes off, told to every peer as event 155; each peer
    /// then makes the blast (case 0x9C: ammunition 12, kind 2, energy 0.75,
    /// downwards) and deletes the grenade.
    pub(super) fn grenades_step(&mut self) {
        let ready: Vec<usize> = self.loose.iter().enumerate().filter(|(_, o)| o.kind() == GRENADE && o.time_alive > GRENADE_FUSE).map(|(i, _)| i).collect();
        for i in ready.into_iter().rev() {
            let grenade = self.loose.remove(i);
            self.tell_everyone_item(&PoolItem { type_id: 155, body: (grenade.id as u32).to_le_bytes().to_vec() });
            self.projectiles.push_impact(12, projectile::kind::FRAGMENTATION, grenade.position(), [0.0, -1.0, 0.0], [0.0; 3], 0.75, true, None);
        }
    }

    /// The host's tick of the chaff (`sub_1404483E0`, type 68): one alive
    /// more than 30 ticks has flown; where its body is, every peer is told
    /// event 118 `spawn_chaff` {position, strength 360}, the host's own
    /// peer too, whose handler (`sub_1406A2AD0` case 0x76) puts the cloud
    /// on the world's list the radars read (`world_fire::Chaff`); and the
    /// object goes (`+4`: event 79 from the object broadcast, as every
    /// peer's copy deletes itself as well).
    pub(super) fn chaff_step(&mut self) {
        let ready: Vec<usize> = self.loose.iter().enumerate().filter(|(_, o)| o.kind() == CHAFF && o.time_alive > CHAFF_FLIGHT).map(|(i, _)| i).collect();
        for i in ready.into_iter().rev() {
            let chaff = self.loose.remove(i);
            let at = chaff.position();
            let mut body = Vec::with_capacity(28);
            for v in at {
                body.extend_from_slice(&v.to_le_bytes());
            }
            body.extend_from_slice(&sw_core::world_fire::CHAFF_STRENGTH.to_le_bytes());
            self.tell_everyone_item(&PoolItem { type_id: 118, body });
            self.world_fires.chaff.push(sw_core::world_fire::Chaff { position: at, left: sw_core::world_fire::CHAFF_STRENGTH });
            self.tell_everyone(&Event::RemoveObject { object_id: chaff.id as u32 });
        }
    }

    /// The burning of the flares before the step (`physics::movables`,
    /// `sub_1402732A0`); one that is over goes, which every peer is told
    /// (event 79).
    pub(super) fn flares_step(&mut self) {
        let Some(physics) = &mut self.physics else { return };
        let mut seed = self.host_seed;
        let mut rand = || {
            seed = seed.wrapping_mul(214_013).wrapping_add(2_531_011);
            (seed >> 16) & 0x7FFF
        };
        let over = physics.flares_tick(&mut self.loose, &mut rand);
        self.host_seed = seed;
        for object_id in over {
            self.loose.retain(|o| o.id as u32 != object_id);
            self.tell_everyone(&Event::RemoveObject { object_id });
        }
    }

    /// Where a body of a vehicle is: the transform of its rigid body
    /// (`body+1728`), columns then its centre of mass.
    fn body_transform(&self, vehicle_id: u32, body: u32) -> Option<[f64; 16]> {
        let vehicle = self.world.as_ref()?.spawned().iter().find(|v| v.id == vehicle_id)?;
        let centre = *vehicle.definition.centres.get(body as usize)?;
        let physics = self.physics.as_ref()?;
        let origin = physics.body_world(vehicle_id, body, centre, [0.0; 3])?;
        let mut m = [0.0f64; 16];
        for axis in 0..3 {
            let mut unit = [0.0f32; 3];
            unit[axis] = 1.0;
            let tip = physics.body_world(vehicle_id, body, centre, unit)?;
            for k in 0..3 {
                m[axis * 4 + k] = tip[k] - origin[k];
            }
        }
        m[12..15].copy_from_slice(&origin);
        m[15] = 1.0;
        Some(m)
    }
}

/// `a * b` of two transforms of columns then place.
fn multiply(a: &[f64; 16], b: &[f64; 16]) -> [f64; 16] {
    let mut m = [0.0f64; 16];
    for col in 0..4 {
        for row in 0..4 {
            m[col * 4 + row] = (0..4).map(|k| a[k * 4 + row] * b[col * 4 + k]).sum();
        }
    }
    m
}

#[cfg(test)]
mod tests {
    use super::facing;
    use super::*;
    use crate::handshake::tests::{good_handshake, AnyTicket};
    use sw_proto::{ClientRequest, Requests};

    fn tick(s: &mut Sessions, cfg: &ServerConfig, msgs: &[Message]) -> Vec<Outgoing> {
        let now = (s.network_tick() as u64 + 1) * 16;
        s.begin_tick(now, 16);
        let mut out = if msgs.is_empty() { Vec::new() } else { s.handle_packet(cfg, &AnyTicket, 1, 42, &sw_proto::encode(msgs).unwrap()) };
        out.extend(s.end_tick());
        out
    }

    fn items(out: &[Outgoing]) -> Vec<PoolItem> {
        let Some(o) = out.iter().find(|o| o.peer_id == 1) else { return Vec::new() };
        o.messages
            .iter()
            .filter_map(|m| match m {
                Message::Update(u) => match &u.events {
                    Pool::Items(items) => Some(items.clone()),
                    _ => None,
                },
                _ => None,
            })
            .flatten()
            .collect()
    }

    fn ask(type_id: u32, body: Vec<u8>) -> Message {
        Message::Request(ClientRequest { peer_id: 1, requests: Requests { items: vec![Request::Other { type_id, body }], rest: None } })
    }

    fn throw(at: [f64; 3], velocity: [f32; 3]) -> Vec<u8> {
        at.iter().flat_map(|v| v.to_le_bytes()).chain(velocity.iter().flat_map(|v| v.to_le_bytes())).collect()
    }

    /// A launched flare is an object of type 63 with its colour and flags,
    /// told also as event 146; a grenade (67) goes off after 180 ticks:
    /// event 155, and the server's copy takes its blast.
    #[test]
    fn a_flare_is_told_and_a_grenade_goes_off_after_three_seconds() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        tick(&mut s, &cfg, &[Message::Handshake(good_handshake())]);
        tick(&mut s, &cfg, &[Message::SetLoaded]);
        let mut flare = throw([1.0, 30.0, 2.0], [0.0, 50.0, 0.0]);
        flare.extend(2.5f32.to_le_bytes());
        flare.extend(0x11223344u32.to_le_bytes());
        flare.extend([1, 0, 1, 0, 1, 0]);
        let out = tick(&mut s, &cfg, &[ask(87, flare.clone())]);
        let got = items(&out);
        let added: Vec<Object> = got.iter().filter_map(|i| match Event::decode_body(i.type_id, &mut sw_proto::Reader::new(&i.body)) {
            Some(Event::AddObject { data, .. }) => Object::decode(&data),
            _ => None,
        }).collect();
        let [f] = &added[..] else { panic!("{got:?}") };
        assert_eq!((f.kind(), f.flare_color, f.flare_smoke, f.flare_parachute, f.flare_infrared, f.flare_state), (63, [0x44, 0x33, 0x22, 0x11], true, false, true, 2));
        assert!(f.is_discard);
        assert_eq!(f.position(), [1.0, 30.0, 2.0]);
        assert_eq!(got.iter().filter(|i| i.type_id == 146).map(|i| i.body.clone()).collect::<Vec<_>>(), [flare[..40].to_vec()]);

        tick(&mut s, &cfg, &[ask(95, throw([0.0, 40.0, 0.0], [1.0, 0.0, 0.0]))]);
        let mut told = Vec::new();
        for _ in 0..185 {
            told.extend(items(&tick(&mut s, &cfg, &[])));
        }
        assert_eq!(told.iter().filter(|i| i.type_id == 155).count(), 1);
        assert!(!s.loose.iter().any(|o| o.kind() == GRENADE));
    }

    /// `sub_14052E810` for each of them: the addons hear of a flare, a
    /// glowstick and a grenade once, as they are made (measured on the
    /// original).
    #[test]
    fn what_is_thrown_is_told_to_the_addons_as_loaded() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        tick(&mut s, &cfg, &[Message::Handshake(good_handshake())]);
        tick(&mut s, &cfg, &[Message::SetLoaded]);
        s.set_addons(&cfg, vec![("Watch".into(), "missions/watch".into(), b"seen = ''
            function onObjectLoad(o) seen = seen .. o .. ';' end".to_vec())]);
        let mut flare = throw([1.0, 30.0, 2.0], [0.0, 50.0, 0.0]);
        flare.extend(2.5f32.to_le_bytes());
        flare.extend(0x11223344u32.to_le_bytes());
        flare.extend([1, 0, 1, 0, 1, 0]);
        let mut ids = String::new();
        let grenade = throw([0.0, 40.0, 0.0], [1.0, 0.0, 0.0]);
        let glowstick = [&grenade[..], &0x11223344u32.to_le_bytes()].concat();
        for (type_id, body) in [(87, flare), (88, glowstick), (95, grenade)] {
            let had: Vec<i32> = s.loose.iter().map(|o| o.id as i32).collect();
            tick(&mut s, &cfg, &[ask(type_id, body)]);
            let new = s.loose.iter().find(|o| !had.contains(&(o.id as i32))).unwrap_or_else(|| panic!("nothing made of {type_id}"));
            ids += &format!("{};", new.id);
        }
        tick(&mut s, &cfg, &[]);
        let seen = s.addons().unwrap().list()[0].global("seen").unwrap();
        let sw_script::mlua::Value::String(seen) = seen else { panic!("{seen:?}") };
        assert_eq!(seen.to_str().unwrap(), ids);
    }

    /// In the world, with bodies for what is thrown.
    fn with_bodies() -> (Sessions, ServerConfig) {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        tick(&mut s, &cfg, &[Message::Handshake(good_handshake())]);
        tick(&mut s, &cfg, &[Message::SetLoaded]);
        s.set_physics(None);
        (s, cfg)
    }

    /// What has a body stays where an addon (`setObjectPos`) or the
    /// streamer's batch puts it, falling on as it did, and its object has
    /// its body's speed (`sub_14049BFF0`, v1.15.33).
    #[test]
    fn a_falling_object_is_put_elsewhere_and_falls_on() {
        use sw_script::addon::Host;
        let (mut s, cfg) = with_bodies();
        let mut stick = throw([1.0, 500.0, 2.0], [0.0, 1.0, 0.0]);
        stick.extend(0x11223344u32.to_le_bytes());
        tick(&mut s, &cfg, &[ask(88, stick)]);
        let id = s.loose.last().unwrap().id as u32;
        for _ in 0..60 {
            tick(&mut s, &cfg, &[]);
        }
        let now = |s: &Sessions| s.loose.iter().find(|o| o.id as u32 == id).map(|o| (o.position(), o.movable_velocity)).unwrap();
        let (at, velocity) = now(&s);
        assert!(at[1] < 499.0 && velocity[1] < -7.0, "{at:?} {velocity:?}");
        s.begin_tick((s.network_tick() as u64 + 1) * 16, 16);
        assert!(crate::session::addon::Game { s: &mut s }.set_object_pos(id, [50.0, 400.0, 60.0]));
        s.end_tick();
        tick(&mut s, &cfg, &[]);
        let (at, faster) = now(&s);
        assert!((at[0] - 50.0).abs() < 0.1 && (at[1] - 400.0).abs() < 0.6 && (at[2] - 60.0).abs() < 0.1, "{at:?}");
        assert!(faster[1] < velocity[1], "{faster:?}");
        s.move_batch(&crate::streamer::Move { offset: [1000.0, 0.0, 0.0], objects: vec![id], vehicles: Vec::new() });
        tick(&mut s, &cfg, &[]);
        assert!((now(&s).0[0] - 1050.0).abs() < 0.1, "{:?}", now(&s));
    }

    /// Request 92's body for a bomb on an object, or on nothing.
    fn bomb(on: u32, m: [f64; 16]) -> Vec<u8> {
        let mut b: Vec<u8> = [u32::MAX, u32::MAX, 0, 0, 0].iter().flat_map(|v| v.to_le_bytes()).collect();
        b.push(0);
        b.extend(on.to_le_bytes());
        b.extend(m.iter().flat_map(|v| v.to_le_bytes()));
        b
    }

    /// A bomb the streamer lets go of is gone for good (`obj+5`), and what
    /// it hung on goes on. One whose object goes in the very tick it is put
    /// on it falls.
    #[test]
    fn an_unloaded_bomb_is_gone_and_one_on_nothing_left_falls() {
        let (mut s, cfg) = with_bodies();
        let at = facing([0.5, 0.0, 0.0], [0.0, 0.0, 1.0]);
        let mut stick = throw([1.0, 900.0, 2.0], [0.0; 3]);
        stick.extend(0u32.to_le_bytes());
        tick(&mut s, &cfg, &[ask(88, stick)]);
        let glow = s.loose.last().unwrap().id as u32;
        tick(&mut s, &cfg, &[ask(92, bomb(glow, at))]);
        let id = s.loose.last().unwrap().id as u32;
        for _ in 0..5 {
            tick(&mut s, &cfg, &[]);
        }
        let ids = |o: &Object| match &o.body {
            ObjectBody::Bomb { bomb, .. } => (bomb.vehicle_id, bomb.body_id, bomb.unique_id),
            _ => unreachable!(),
        };
        let place = |s: &Sessions, id: u32| s.loose.iter().find(|o| o.id as u32 == id).unwrap().position();
        assert_eq!(ids(s.loose.last().unwrap()), (-1, -1, glow as i32));
        s.let_object_go(id);
        assert!(s.streamer.away.iter().all(|o| o.id as u32 != id));
        let from = place(&s, glow);
        for _ in 0..60 {
            tick(&mut s, &cfg, &[]);
        }
        assert!(place(&s, glow)[1] < from[1] - 3.0);
        // The object goes in the tick of the request.
        tick(&mut s, &cfg, &[ask(92, bomb(glow, at))]);
        let id = s.loose.last().unwrap().id as u32;
        s.loose.retain(|o| o.id as u32 != glow);
        let from = place(&s, id);
        for _ in 0..60 {
            tick(&mut s, &cfg, &[]);
        }
        assert_eq!(ids(s.loose.last().unwrap()), (-1, -1, -1));
        assert!(place(&s, id)[1] < from[1] - 3.0, "it falls");
    }

    /// Numbers that are none in the requests that make bodies: refused, and
    /// the world goes on. A matrix that turns nothing makes a bomb all the
    /// same.
    #[test]
    fn requests_with_no_numbers_make_nothing() {
        let (mut s, cfg) = with_bodies();
        let there = s.loose.len();
        let tail = |mut b: Vec<u8>, more: usize| {
            b.extend(vec![0; more]);
            b
        };
        for bad in [f64::NAN, f64::INFINITY] {
            for (at, velocity) in [([0.0, bad, 0.0], [0.0; 3]), ([0.0, 90.0, 0.0], [0.0, bad as f32, 0.0])] {
                let asks = [ask(87, tail(throw(at, velocity), 14)), ask(88, tail(throw(at, velocity), 4)), ask(95, throw(at, velocity))];
                for a in asks {
                    tick(&mut s, &cfg, &[a]);
                }
            }
            let mut m = facing([0.0, 90.0, 0.0], [0.0, 0.0, 1.0]);
            m[5] = bad;
            tick(&mut s, &cfg, &[ask(92, bomb(u32::MAX, m))]);
        }
        assert_eq!(s.loose.len(), there);
        tick(&mut s, &cfg, &[ask(92, bomb(u32::MAX, [0.0; 16]))]);
        for far in [1e30, f64::MAX] {
            tick(&mut s, &cfg, &[ask(92, bomb(u32::MAX, [far; 16])), ask(95, throw([far, 0.0, -far], [f32::MAX; 3]))]);
        }
        let mut stick = throw([1.0, 500.0, 2.0], [0.0; 3]);
        stick.extend(0u32.to_le_bytes());
        tick(&mut s, &cfg, &[ask(88, stick)]);
        for _ in 0..60 {
            tick(&mut s, &cfg, &[]);
        }
        let stick = s.loose.iter().find(|o| o.kind() == GLOWSTICK).unwrap().position();
        assert!(stick[1] < 496.0 && stick[1] > 490.0, "{stick:?}");
    }

    /// An object with a lifespan goes once it is older than it, not when it
    /// is as old (`sub_14049BFF0`, v1.15.33), and everybody is told.
    #[test]
    fn an_object_goes_when_it_is_older_than_its_lifespan() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        tick(&mut s, &cfg, &[Message::Handshake(good_handshake())]);
        tick(&mut s, &cfg, &[Message::SetLoaded]);
        let mut stick = throw([1.0, 30.0, 2.0], [0.0, 1.0, 0.0]);
        stick.extend(0x11223344u32.to_le_bytes());
        tick(&mut s, &cfg, &[ask(88, stick)]);
        let o = s.loose.iter_mut().find(|o| o.kind() == GLOWSTICK).expect("a glowstick");
        o.lifespan = o.time_alive + 3;
        let id = o.id as u32;
        let mut ticks = 0;
        let told = loop {
            ticks += 1;
            assert!(ticks < 10);
            let out = tick(&mut s, &cfg, &[]);
            if !s.loose.iter().any(|o| o.id as u32 == id) {
                break items(&out);
            }
        };
        assert_eq!(ticks, 4);
        assert!(told.iter().any(|i| i.type_id == 79 && i.body[..4] == id.to_le_bytes()), "{told:?}");
    }

    #[test]
    fn an_item_thrown_faces_along_its_flight() {
        let m = facing([1.0, 2.0, 3.0], [0.0, 5.0, 0.0]);
        // Its z axis along the flight, its place where it was let go.
        assert!((m[8] - 0.0).abs() < 1e-6 && (m[9] - 1.0).abs() < 1e-6 && m[10].abs() < 1e-6);
        assert_eq!(&m[12..16], &[1.0, 2.0, 3.0, 1.0]);
        let straight = facing([0.0; 3], [0.0, 0.0, 2.0]);
        assert_eq!(straight[0], 1.0);
        assert_eq!(straight[10], 1.0);
    }
}
