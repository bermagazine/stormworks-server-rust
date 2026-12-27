//! Requests the original does nothing with but pass on.
//!
//! For most of what a player does - pressing keys, climbing a ladder, sitting
//! down, waving, pushing a button of a vehicle - the original's request
//! handler (`sub_140698FF0`) keeps no state: it turns the request into one
//! event and queues that for the players in the game. Each client then acts
//! the event out on the character or the vehicle it belongs to.
//!
//! The table below lists the requests handled that way here, with the event
//! each becomes, how the event's body is put together from the request's,
//! and who gets it. Both layouts are read from the serializers of the
//! original (`reference/notes/c2s_requests.md`, `relay_events.md`); none of
//! these has been seen from a real client yet except the three input
//! requests.

use sw_proto::PoolItem;

/// How an event's body is made from the request's.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Form {
    /// The sender's peer id (`u16`), then the request's body.
    PeerThenBody,
    /// The sender's peer id, then this many leading bytes of the body.
    PeerThenPrefix(usize),
    /// This many leading bytes of the body, the sender's peer id, the rest.
    PeerAfter(usize),
    /// The request's body as it is.
    Body,
    /// The body, then a zero byte (a flag the handler leaves off).
    BodyThenZero,
    /// The sender's peer id, the body, then a zero byte.
    PeerBodyZero,
    /// The object id of the sender's character (`u32`), then the body.
    /// Nothing is passed on for a sender without a character.
    CharacterThenBody,
    /// `use_vehicle_inventory`: the peer id, the first 4 bytes of the body,
    /// then its last 22 (the item) before the 20 in between (the place on
    /// the vehicle).
    VehicleInventory,
    /// The body, then a 4x4 matrix of `f32` that is the identity.
    BodyThenIdentity,
    /// `set_master_data`: the sender's peer id as a `u32` in place of the
    /// body's first 4 bytes.
    PeerForFirstWord,
}

/// Who gets the event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum To {
    /// Every player in the game, the sender too.
    All,
    /// Every player in the game but the sender.
    Others,
}

/// Request type, the event it becomes, how, and for whom.
pub const RELAYS: &[(u32, u32, Form, To)] = &[
    // set_input -> set_input: the request's trailing u32 is not passed on.
    (1, 7, Form::PeerThenPrefix(65), To::All),
    // use_interactable
    (5, 22, Form::PeerThenBody, To::All),
    // pickup_movable_object
    (6, 23, Form::Body, To::All),
    // set_throwing
    (8, 24, Form::PeerThenBody, To::All),
    // repair_vehicle
    (9, 25, Form::PeerThenBody, To::All),
    // use_vehicle_button: the button's name, a string at the end of the
    // request, is not passed on (the original hands it to its scripts).
    (10, 26, Form::PeerThenPrefix(34), To::All),
    // set_vehicle_button_float_input: passed on, and the server's own
    // keypad takes it too (`Session::keypad_input`).
    (11, 27, Form::PeerThenBody, To::All),
    // attach_character_to_seat: the character id comes before the peer id.
    (12, 20, Form::PeerAfter(4), To::All),
    // detach_character_from_seat
    (13, 21, Form::PeerThenBody, To::All),
    // attach_to_ladder -> attach_character_to_ladder
    (14, 15, Form::PeerThenBody, To::All),
    // detach_from_ladder -> detach_character_from_ladder
    (15, 16, Form::PeerThenBody, To::All),
    // attach_to_handle
    (16, 17, Form::PeerThenBody, To::All),
    // attach_to_scope
    (17, 18, Form::PeerThenBody, To::All),
    // detach_from_scope
    (18, 19, Form::PeerThenBody, To::All),
    // attach_character_to_character
    (19, 14, Form::PeerThenBody, To::All),
    // character_follow_character
    (20, 13, Form::PeerThenBody, To::All),
    // teleport -> teleport_player
    (24, 85, Form::PeerBodyZero, To::All),
    // spawn_fish
    (39, 104, Form::Body, To::All),
    // play_emote_index
    (45, 95, Form::PeerThenBody, To::All),
    // use_vehicle_inventory
    (53, 32, Form::VehicleInventory, To::All),
    // recover_character
    (56, 101, Form::Body, To::All),
    // sync_character_health
    (57, 103, Form::Body, To::All),
    // set_master_data
    (66, 119, Form::PeerForFirstWord, To::All),
    // set_parachute_open
    (68, 33, Form::PeerThenBody, To::All),
    // sync_item_slot -> set_inventory_item: the character is the request's own.
    (76, 38, Form::BodyThenZero, To::All),
    // set_active_inventory_slot
    (80, 39, Form::CharacterThenBody, To::Others),
    // on_use_inventory_equipment
    (81, 40, Form::CharacterThenBody, To::Others),
    // play_equipment_sfx
    (82, 41, Form::Body, To::All),
    // use_rope_hook
    (83, 34, Form::PeerThenBody, To::All),
    // reload_ammo_belt
    (84, 35, Form::PeerThenBody, To::All),
    // load_coal
    (85, 36, Form::PeerThenBody, To::All),
    // set_manual_door
    (86, 145, Form::PeerThenBody, To::All),
    // extinguish_vehicle_body_fire
    (91, 152, Form::Body, To::All),
    // spawn_projectile: the sender has made its own.
    (94, 156, Form::Body, To::Others),
    // reload_handheld_equipment
    (98, 158, Form::Body, To::All),
    // set_input_buttons
    (100, 166, Form::PeerThenBody, To::All),
    // set_input_axis
    (101, 167, Form::PeerThenBody, To::All),
    // set_input_move
    (102, 168, Form::PeerThenBody, To::All),
    // set_fishing_state
    (108, 180, Form::CharacterThenBody, To::All),
    // hook_fish
    (110, 179, Form::BodyThenIdentity, To::All),
    // snap_rope
    (111, 183, Form::PeerThenBody, To::All),
    // load_fish
    (112, 193, Form::PeerThenBody, To::All),
];

/// The event a request of `type_id` is passed on as, and for whom; `None`
/// when the request is not one of those that are only passed on, or needs a
/// character the sender does not have. `character` is the object id of the
/// sender's character.
pub fn event(type_id: u32, sender: u16, character: Option<u32>, body: &[u8]) -> Option<(PoolItem, To)> {
    let (_, event_type, form, to) = *RELAYS.iter().find(|(request, ..)| *request == type_id)?;
    let peer = sender.to_le_bytes();
    let part = |from: usize, to: usize| &body[from.min(body.len())..to.min(body.len())];
    let body = match form {
        Form::PeerThenBody => [&peer[..], body].concat(),
        Form::PeerThenPrefix(n) => [&peer[..], part(0, n)].concat(),
        Form::PeerAfter(n) => [part(0, n), &peer[..], part(n, usize::MAX)].concat(),
        Form::Body => body.to_vec(),
        Form::BodyThenZero => [body, &[0]].concat(),
        Form::PeerBodyZero => [&peer[..], body, &[0]].concat(),
        Form::CharacterThenBody => [&character?.to_le_bytes()[..], body].concat(),
        Form::VehicleInventory => [&peer[..], part(0, 4), part(24, 46), part(4, 24)].concat(),
        Form::BodyThenIdentity => {
            let identity: Vec<u8> = (0..16).flat_map(|i| (if i % 5 == 0 { 1.0f32 } else { 0.0 }).to_le_bytes()).collect();
            [body, &identity].concat()
        }
        Form::PeerForFirstWord => [&u32::from(sender).to_le_bytes()[..], part(4, usize::MAX)].concat(),
    };
    Some((PoolItem { type_id: event_type, body }, to))
}

/// Whether an event type is one a request is passed on as.
pub fn is_relayed_event(event_type: u32) -> bool {
    RELAYS.iter().any(|(_, event, ..)| *event == event_type)
}

/// Whether a request type is only passed on.
pub fn is_relayed_request(type_id: u32) -> bool {
    RELAYS.iter().any(|(request, ..)| *request == type_id)
}

#[cfg(test)]
mod tests {
    use super::*;
    use sw_proto::request::{layout, Part};

    #[test]
    fn every_relayed_request_exists_and_none_is_listed_twice() {
        let mut seen = Vec::new();
        for (request, ..) in RELAYS {
            assert!(layout(*request).is_some(), "request {request} is not in the catalog");
            assert!(!seen.contains(request), "request {request} is listed twice");
            seen.push(*request);
        }
    }

    #[test]
    fn events_have_the_sizes_their_serializers_read() {
        // Event sizes as read from the original's event serializers, for the
        // requests whose body has a fixed size.
        let sizes = [
            (1, 67),
            (5, 7),
            (6, 21),
            (8, 3),
            (9, 50),
            (11, 30),
            (12, 26),
            (13, 6),
            (14, 30),
            (15, 18),
            (16, 25),
            (17, 22),
            (18, 2),
            (19, 10),
            (20, 10),
            (24, 27),
            (39, 48),
            (45, 6),
            (53, 48),
            (56, 9),
            (57, 21),
            (66, 8),
            (68, 3),
            (76, 31),
            (80, 8),
            (81, 42),
            (83, 61),
            (84, 49),
            (85, 49),
            (86, 24),
            (91, 8),
            (94, 64),
            (98, 8),
            (100, 18),
            (101, 7),
            (102, 18),
            (108, 20),
            (110, 84),
            (111, 23),
            (112, 49),
        ];
        for (request, event_size) in sizes {
            let (_, parts) = layout(request).unwrap();
            let body_size: usize = parts
                .iter()
                .map(|p| match p {
                    Part::Fixed(n) => *n,
                    other => panic!("request {request} has a part of no fixed size: {other:?}"),
                })
                .sum();
            let (item, _) = event(request, 0x0102, Some(7), &vec![0xEE; body_size]).unwrap();
            assert_eq!(item.body.len(), event_size, "request {request}");
        }
        // Every row is either in that list or has a body of no fixed size.
        for (request, ..) in RELAYS {
            let fixed = layout(*request).unwrap().1.iter().all(|p| matches!(p, Part::Fixed(_)));
            assert_eq!(fixed, sizes.iter().any(|(r, _)| r == request), "request {request}");
        }
    }

    #[test]
    fn the_peer_id_goes_where_the_event_has_it() {
        let made = |request, sender, body: &[u8]| event(request, sender, Some(0x0A0B0C0D), body).unwrap().0;
        // set_input_axis: axis 2, value 1.0, from peer 5.
        let item = made(101, 5, &[2, 0, 0, 0x80, 0x3f]);
        assert_eq!((item.type_id, &item.body[..]), (167, &[5, 0, 2, 0, 0, 0x80, 0x3f][..]));
        // attach_character_to_seat: character, then the peer, then the seat.
        let body: Vec<u8> = (1..=24).collect();
        let item = made(12, 0x0201, &body);
        assert_eq!(item.type_id, 20);
        assert_eq!(&item.body[..6], [1, 2, 3, 4, 0x01, 0x02]);
        assert_eq!(&item.body[6..], &body[4..]);
        // set_input: 65 bytes of input are passed on, the last 4 are not.
        let item = made(1, 3, &[7; 69]);
        assert_eq!((item.type_id, item.body.len()), (7, 67));
        // pickup_movable_object goes out as it came.
        let item = made(6, 3, &[9; 21]);
        assert_eq!((item.type_id, item.body), (23, vec![9; 21]));
        // A request the server has to act on is not in the table.
        assert!(event(47, 1, Some(1), &[0; 56]).is_none());
        assert!(is_relayed_request(100) && !is_relayed_request(47));
        assert!(is_relayed_event(166) && !is_relayed_event(11));
    }

    #[test]
    fn what_is_done_to_a_vehicle_is_passed_on() {
        let made = |request, body: &[u8]| event(request, 0x0201, Some(0x0A0B0C0D), body).unwrap();
        // use_vehicle_button: 34 bytes of where and how, then the button's
        // name, which stays behind.
        let mut press: Vec<u8> = (1..=34).collect();
        press.extend([5, 0]);
        press.extend(b"start");
        let (item, to) = made(10, &press);
        assert_eq!((item.type_id, to, item.body.len()), (26, To::All, 36));
        assert_eq!((&item.body[..2], &item.body[2..]), (&[1, 2][..], &press[..34]));
        // use_vehicle_inventory: the item comes forward of the place.
        let body: Vec<u8> = (0..46).collect();
        let (item, _) = made(53, &body);
        assert_eq!(item.type_id, 32);
        assert_eq!(item.body, [&[1, 2][..], &body[0..4], &body[24..46], &body[4..24]].concat());
        // set_manual_door, snap_rope: the peer and the body.
        let (item, _) = made(86, &[3; 22]);
        assert_eq!((item.type_id, &item.body[..2], item.body.len()), (145, &[1, 2][..], 24));
        let (item, _) = made(111, &[3; 21]);
        assert_eq!((item.type_id, item.body.len()), (183, 23));
    }

    #[test]
    fn what_a_character_does_goes_under_its_object_id() {
        // set_active_inventory_slot: to the others, under the character.
        let (item, to) = event(80, 2, Some(0x0A0B0C0D), &[4, 0, 0, 0]).unwrap();
        assert_eq!((item.type_id, to, &item.body[..]), (39, To::Others, &[0x0D, 0x0C, 0x0B, 0x0A, 4, 0, 0, 0][..]));
        // Nothing for a player without a character.
        assert!(event(80, 2, None, &[4, 0, 0, 0]).is_none());
        assert!(event(108, 2, None, &[0; 16]).is_none());
        // spawn_projectile: as it came, but not back to the one who shot.
        let (item, to) = event(94, 2, None, &[8; 64]).unwrap();
        assert_eq!((item.type_id, to, item.body), (156, To::Others, vec![8; 64]));
        // sync_item_slot: the request's own character id, and a flag left off.
        let (item, to) = event(76, 2, None, &[6; 30]).unwrap();
        assert_eq!((item.type_id, to, item.body.len(), item.body[30]), (38, To::All, 31, 0));
        // teleport: peer, where, and a flag left off.
        let (item, _) = event(24, 0x0201, None, &[9; 24]).unwrap();
        assert_eq!((item.type_id, &item.body[..2], item.body[26]), (85, &[1, 2][..], 0));
        // set_master_data: the peer id takes the place of the first field.
        let (item, _) = event(66, 0x0201, None, &[1, 1, 1, 1, 5, 6, 7, 8]).unwrap();
        assert_eq!((item.type_id, &item.body[..]), (119, &[1, 2, 0, 0, 5, 6, 7, 8][..]));
        // hook_fish: an identity matrix follows.
        let (item, _) = event(110, 2, None, &[2; 20]).unwrap();
        assert_eq!((item.type_id, item.body.len()), (179, 84));
        let matrix: Vec<f32> = item.body[20..].chunks(4).map(|c| f32::from_le_bytes(c.try_into().unwrap())).collect();
        assert_eq!(matrix, [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]);
    }
}
