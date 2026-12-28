//! What a player picks up, puts down and throws: requests 6
//! `pickup_movable_object` and 8 `set_throwing`. Both are passed on to
//! everybody as events 23 and 24 (`relay`), and the server's own copy takes
//! them as its hidden peer does (v1.15.33 `sub_14064BA50`,
//! `sub_14064BDB0`); the object's body is then pulled along
//! (`crate::physics::carrying`). Who joins meanwhile is told in the
//! character's `attach_state`.
//!
//! Characters, animals and creatures are carried by other requests.

use super::*;
use sw_proto::object::{AttachState, SceneAttachment, VehicleAttachment};

impl Sessions {
    /// Event 23: `u32` character, `u32` object, `bool` whether it is taken,
    /// `3 x f32` where on the object.
    pub(super) fn carry_request(&mut self, body: &[u8]) {
        if body.len() < 21 {
            return;
        }
        let word = |at: usize| u32::from_le_bytes(body[at..at + 4].try_into().expect("4 bytes"));
        let (character, object_id) = (word(0), word(4));
        if self.creature_mind(character).is_some() {
            self.creature_carries(character, (body[8] != 0).then_some(object_id));
            return;
        }
        if body[8] == 0 {
            self.put_down(character);
            return;
        }
        // Out of a dog's mouth.
        if let Some(dog) = self.physics.as_ref().and_then(|p| p.mouth_with(object_id)) {
            self.creature_carries(dog, None);
        }
        let point = [9, 13, 17].map(|at| f32::from_bits(word(at)));
        self.adopt_recorded(object_id);
        let Some(physics) = self.physics.as_mut() else { return };
        // It has to be in the world, with a movable.
        let Some(object) = self.loose.iter().find(|o| o.id as u32 == object_id) else { return };
        let segments = match object.body {
            Body::Drill { segments } => Some(segments),
            _ if crate::physics::has_movable(object) => None,
            _ => return,
        };
        if physics.take_object(character, object_id, &object.transform, segments, point) {
            if let Some(attach) = self.attach_state(character) {
                attach.carrying_object = SceneAttachment { scene_object_id: object_id as i32, is_attached: true };
            }
            // A dog that is away has it no more when it comes back.
            if let Some(at) = self.streamer.finds.iter().position(|(thing, _)| *thing == object_id) {
                let (_, creature) = self.streamer.finds.swap_remove(at);
                if let Some(Body::Creature { vitals, .. }) = self.streamer.away.get_mut(creature).map(|o| &mut o.body) {
                    vitals.attach.carrying_object = SceneAttachment::default();
                }
            }
        }
    }

    /// Event 24 `set_throwing` for the sender's character.
    pub(super) fn throwing_request(&mut self, index: usize, body: &[u8]) {
        let (Some(&on), Some(character)) = (body.first(), self.peers[index].character.as_ref().map(|c| c.id as u32)) else { return };
        if let Some(physics) = self.physics.as_mut() {
            physics.set_throwing(character, on != 0);
        }
    }

    /// The character lets go of what it carries (`sub_1404A3A60`): the
    /// object's age starts again.
    pub(super) fn put_down(&mut self, character: u32) {
        let Some(object) = self.physics.as_mut().and_then(|p| p.drop_object(character)) else { return };
        if let Some(object) = self.loose.iter_mut().find(|o| o.id as u32 == object) {
            object.time_alive = 0;
        }
        if let Some(attach) = self.attach_state(character) {
            attach.carrying_object = SceneAttachment::default();
        }
    }

    /// One hand (`Some(first)`), or both, let go of the handle they hold
    /// (`sub_1404A0900`, `sub_1404A0AD0`).
    pub(super) fn hands_off(&mut self, character: u32, first: Option<bool>) {
        let peer = self.peers.iter().find(|p| p.character.as_ref().is_some_and(|c| c.id as u32 == character)).map(|p| p.peer_id);
        if let (Some(peer), Some(world)) = (peer, self.world.as_mut()) {
            for logic in world.spawned_mut().iter_mut().filter_map(|v| v.logic.as_mut()) {
                logic.let_go(peer, first);
            }
        }
        if let Some(physics) = self.physics.as_mut() {
            physics.drop_handle(character, first);
        }
        if let Some(attach) = self.attach_state(character) {
            for hand in [true, false] {
                if first.map_or(true, |f| f == hand) {
                    *hand_of(attach, hand) = VehicleAttachment::default();
                }
            }
        }
    }

    /// The hands' tick (`sub_14062E720`): what they hold is pulled, the
    /// clients are told of the pushes on vehicles, and what got out of
    /// reach is let go, which no event says.
    pub(super) fn hands_step(&mut self) {
        let (Some(physics), Some(world)) = (self.physics.as_mut(), self.world.as_ref()) else { return };
        // An object that left the world is held no more (`sub_1404A5D80`).
        let loose = &self.loose;
        let lost = physics.forget_held(|id| loose.iter().any(|o| o.id as u32 == id));
        let (told, gone) = physics.hands_tick(world.spawned());
        for item in &told {
            self.tell_everyone_item(item);
        }
        for character in lost {
            if let Some(attach) = self.attach_state(character) {
                attach.carrying_object = SceneAttachment::default();
            }
        }
        for (character, object) in gone.objects {
            if let Some(object) = self.loose.iter_mut().find(|o| o.id as u32 == object) {
                object.time_alive = 0;
            }
            if let Some(attach) = self.attach_state(character) {
                attach.carrying_object = SceneAttachment::default();
            }
        }
        for (character, first) in gone.handles {
            self.hands_off(character, Some(first));
        }
    }

    pub(super) fn attach_state(&mut self, character: u32) -> Option<&mut AttachState> {
        match &mut self.character_by_id(character)?.body {
            Body::Character { vitals, .. } => Some(&mut vitals.attach),
            _ => None,
        }
    }

    /// An object of the recorded world becomes one of the server's own when
    /// a hand takes it: where its last event 80 left it. The players have
    /// it already.
    fn adopt_recorded(&mut self, object_id: u32) {
        if self.physics.is_none() || self.loose.iter().any(|o| o.id as u32 == object_id) {
            return;
        }
        let Some(world) = self.world.as_mut() else { return };
        if !world.has_object(object_id) {
            return;
        }
        let synced = world.synced_objects().into_iter().find(|s| s.id == object_id).and_then(|s| s.event);
        let Some(mut object) = world.take_object(object_id, crate::physics::has_movable) else { return };
        if let Some(Event::SyncObjectPhysics { data, .. }) = synced {
            if let Some((transform, velocity)) = crate::physics::read_movable_blob(&data) {
                (object.transform, object.movable_velocity) = (transform, velocity);
            }
        }
        self.loose.push(object);
    }
}

/// The block of a hand in the attach state: the first hand's (`+8568`) is
/// the last of the two (`object+1176`), the other's the one before
/// (`+1152`).
pub(super) fn hand_of(attach: &mut AttachState, first: bool) -> &mut VehicleAttachment {
    if first {
        &mut attach.vehicle_handle_right
    } else {
        &mut attach.vehicle_handle_left
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::super::tests::{of_type, request, tick, two_in_the_world};
    use super::*;

    const HERE: [f64; 3] = [0.0, 50.0, 0.0];

    /// A player at [`HERE`] and a crate two metres from it, in the air.
    fn with_a_crate() -> (Sessions, ServerConfig, u32, u32) {
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let character = s.peers[1].character.as_mut().unwrap();
        character.transform[12..15].copy_from_slice(&HERE);
        let character = character.id as u32;
        // A prop of the first movable type (object 2).
        let mut object = Object::new(900, Body::Other(2), std::array::from_fn(|i| f64::from(u8::from(i % 5 == 0))));
        object.movable_scale = 1.0;
        object.transform[12..15].copy_from_slice(&[HERE[0], HERE[1], HERE[2] - 2.0]);
        s.add_loose(object);
        (s, cfg, character, 900)
    }

    fn pick(character: u32, object: u32, take: bool) -> Message {
        let mut body: Vec<u8> = [character, object].iter().flat_map(|v| v.to_le_bytes()).collect();
        body.push(u8::from(take));
        body.extend([0u8; 12]);
        request(2, vec![Request::Other { type_id: 6, body }])
    }

    fn place(s: &Sessions, object: u32) -> [f64; 3] {
        s.loose.iter().find(|o| o.id as u32 == object).unwrap().position()
    }

    pub(in crate::session) fn stand(s: &mut Sessions, at: [f64; 3]) {
        let character = s.peers[1].character.as_mut().unwrap();
        character.transform[12..15].copy_from_slice(&at);
        let id = character.id as u32;
        s.physics.as_mut().unwrap().teleport_character(id, at);
    }

    fn far(a: [f64; 3], b: [f64; 3]) -> f64 {
        [0, 1, 2].map(|k| (a[k] - b[k]).powi(2)).iter().sum::<f64>().sqrt()
    }

    /// A crate has a body and falls; held it stays before its holder, goes
    /// with them and is not told by event 80; let go, it falls again.
    #[test]
    fn a_crate_falls_is_carried_and_put_down() {
        let (mut s, cfg, character, id) = with_a_crate();
        for _ in 0..10 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        let fallen = place(&s, id);
        assert!(fallen[1] < HERE[1] - 0.05, "{fallen:?}");
        let out = tick(&mut s, &cfg, 2, 43, &[pick(character, id, true)]);
        assert_eq!(of_type(&out, 1, 23).len(), 1);
        assert!(s.attach_state(character).unwrap().carrying_object.is_attached);
        assert_eq!(s.attach_state(character).unwrap().carrying_object.scene_object_id, id as i32);
        // The holder walks three metres off; the crate comes along.
        let mut told = 0;
        for k in 0..180 {
            stand(&mut s, [f64::from(k.min(60)) * 0.05, HERE[1], HERE[2]]);
            let out = tick(&mut s, &cfg, 2, 43, &[]);
            told += of_type(&out, 1, 80).iter().filter(|b| b[..4] == id.to_le_bytes()).count();
        }
        let (at, holder) = (place(&s, id), [3.0, HERE[1], HERE[2]]);
        assert!(far(at, holder) > 1.5 && far(at, holder) < 2.9, "{at:?}");
        assert_eq!(told, 0);
        tick(&mut s, &cfg, 2, 43, &[pick(character, id, false)]);
        assert!(!s.attach_state(character).unwrap().carrying_object.is_attached);
        for _ in 0..30 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        assert!(place(&s, id)[1] < at[1] - 0.5, "{:?}", place(&s, id));
    }

    /// What the character's object says it carries it takes up again, and
    /// what it does not say it lets go of (`sub_1406363A0`).
    #[test]
    fn hands_do_what_the_object_says() {
        let (mut s, cfg, character, id) = with_a_crate();
        tick(&mut s, &cfg, 2, 43, &[]);
        s.attach_state(character).unwrap().carrying_object = SceneAttachment { scene_object_id: id as i32, is_attached: true };
        tick(&mut s, &cfg, 2, 43, &[]);
        assert_eq!(s.physics.as_ref().unwrap().carried_by(character), Some(id));
        s.attach_state(character).unwrap().carrying_object = SceneAttachment::default();
        tick(&mut s, &cfg, 2, 43, &[]);
        assert_eq!(s.physics.as_ref().unwrap().carried_by(character), None);
    }

    /// More than five metres away it is let go; dead hands hold nothing.
    #[test]
    fn what_is_out_of_reach_or_in_dead_hands_is_let_go() {
        let (mut s, cfg, character, id) = with_a_crate();
        tick(&mut s, &cfg, 2, 43, &[]);
        tick(&mut s, &cfg, 2, 43, &[pick(character, id, true)]);
        assert_eq!(s.physics.as_ref().unwrap().carried_by(character), Some(id));
        stand(&mut s, [HERE[0], HERE[1], HERE[2] + 9.0]);
        for _ in 0..3 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        assert_eq!(s.physics.as_ref().unwrap().carried_by(character), None);
        assert!(!s.attach_state(character).unwrap().carrying_object.is_attached);
        let at = place(&s, id);
        stand(&mut s, [at[0], at[1], at[2] + 2.0]);
        tick(&mut s, &cfg, 2, 43, &[]);
        tick(&mut s, &cfg, 2, 43, &[pick(character, id, true)]);
        assert_eq!(s.physics.as_ref().unwrap().carried_by(character), Some(id));
        s.let_go_of_all(character);
        assert_eq!(s.physics.as_ref().unwrap().carried_by(character), None);
    }

    /// A throw charged for a second sends it away from its holder.
    #[test]
    fn a_charged_throw_sends_it_off() {
        let speed = |charge: usize| {
            let (mut s, cfg, character, id) = with_a_crate();
            tick(&mut s, &cfg, 2, 43, &[]);
            tick(&mut s, &cfg, 2, 43, &[pick(character, id, true)]);
            for _ in 0..60 {
                tick(&mut s, &cfg, 2, 43, &[]);
            }
            if charge > 0 {
                let on = request(2, vec![Request::Other { type_id: 8, body: vec![1] }]);
                tick(&mut s, &cfg, 2, 43, &[on]);
                (1..charge).for_each(|_| drop(tick(&mut s, &cfg, 2, 43, &[])));
            }
            tick(&mut s, &cfg, 2, 43, &[pick(character, id, false)]);
            tick(&mut s, &cfg, 2, 43, &[]);
            let (from, _) = (place(&s, id), ());
            for _ in 0..10 {
                tick(&mut s, &cfg, 2, 43, &[]);
            }
            let to = place(&s, id);
            ((to[0] - from[0]).powi(2) + (to[2] - from[2]).powi(2)).sqrt()
        };
        let (dropped, thrown) = (speed(0), speed(60));
        assert!(dropped < 0.2, "{dropped}");
        assert!(thrown > 1.0, "{thrown}");
    }

    /// The ghost (`--ghost`) takes what lies on its way, carries it round
    /// and throws it, and everybody is told as of a player.
    #[test]
    fn the_ghost_carries_a_crate_and_throws_it() {
        let (mut s, cfg, _, id) = with_a_crate();
        s.add_ghost(Some(HERE));
        let (mut takes, mut throws, mut told_while_held, mut before) = (Vec::new(), 0, 0, 0);
        let ghost = |s: &Sessions| s.ghost.as_ref().unwrap().character.position();
        for _ in 0..GHOST_LAP_TICKS + 40 {
            if s.ghost.as_ref().unwrap().holds.is_none() && takes.is_empty() {
                s.physics.as_mut().unwrap().place_movable(id, [HERE[0], HERE[1], HERE[2]]);
            }
            let out = tick(&mut s, &cfg, 2, 43, &[]);
            takes.extend(of_type(&out, 1, 23).iter().map(|b| (b[4..8] == id.to_le_bytes(), b[8])));
            throws += of_type(&out, 1, 24).len();
            if s.ghost.as_ref().unwrap().holds.is_some() {
                told_while_held += of_type(&out, 1, 80).iter().filter(|b| b[..4] == id.to_le_bytes()).count();
                assert!(far(place(&s, id), ghost(&s)) < 5.0, "{:?} from {:?}", place(&s, id), ghost(&s));
                // What the clients are told of its look is where the crate
                // is held: before it.
                if let Some(event) = of_type(&out, 1, 168).last() {
                    assert_eq!(event[..2], GHOST_PEER.to_le_bytes());
                    let yaw = f32::from_le_bytes(event[10..14].try_into().unwrap()) as f64;
                    let (at, from) = (place(&s, id), ghost(&s));
                    before += i32::from((at[0] - from[0]) * yaw.sin() + (at[2] - from[2]) * yaw.cos() > 0.5);
                }
            }
        }
        assert_eq!((takes, throws), (vec![(true, 1), (true, 0)], 1));
        assert!(told_while_held <= 1, "{told_while_held}");
        assert!(before > 80, "{before} of the 92 looks told while it held the crate");
        assert!(far(place(&s, id), ghost(&s)) > 5.0);
    }

    /// `server.setObjectPos` moves the body too: it falls from there.
    #[test]
    fn an_object_put_elsewhere_falls_from_there() {
        let (mut s, cfg, _, id) = with_a_crate();
        for _ in 0..3 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        s.physics.as_mut().unwrap().place_movable(id, [100.0, 80.0, 0.0]);
        for _ in 0..10 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        let at = place(&s, id);
        assert!((at[0] - 100.0).abs() < 0.5 && at[1] < 80.0 && at[1] > 75.0, "{at:?}");
    }
}
