//! What the original server does to its own copy of a player's character
//! when it applies the events about it (`reference/notes/player_characters.md`).
//!
//! The original has a hidden peer of its own that is sent every event
//! queued for everybody and applies it with the code a client uses
//! (`sub_1406A2AD0`). This server has none, so it does those applies here,
//! to the character objects it keeps: a player who joins later is sent the
//! character as it is, with what it holds, how it looks and how it is.
//!
//! Nothing here was checked against a real client.

use sw_proto::object::{Body, Inventory, Item, Object};
use sw_proto::PoolItem;

/// The items whose use event 40 shows on the character.
const PARACHUTE: u32 = 4;
const FLASHLIGHT: u32 = 15;
/// The items that spray.
pub const EXTINGUISHER: u32 = 10;
pub const HOSE: u32 = 16;

/// Slots a character's inventory has on the wire: 1 to 10; slot 10 is the
/// outfit. The original keeps a slot 0 as well, which is never sent or
/// saved and which its request handlers take for "no slot"
/// (`sub_140449380`, `sub_1401937A0`).
pub const SLOTS: u32 = 10;
/// The outfit's slot.
pub const OUTFIT_SLOT: u32 = 10;

/// What `respawn_character` (event 99) sets when it is applied
/// (`sub_1405F7E20`).
pub const RESPAWN_HEALTH: f32 = 100.0;
pub const RESPAWN_TEMPERATURE: f32 = 15.0;
/// What a revived character has (`recover_character` with its flag set,
/// `sub_1405F8250`).
pub const REVIVED_HEALTH: f32 = 10.0;
/// The count of a character's incapacitated ticks when it is not
/// incapacitated, and the lifespan of a dropped item, in ticks.
pub const FULL_TICKS: u32 = 36000;

/// The item in slot `slot` (1 to 10) of a character; `None` for another
/// slot or something that is not a character.
pub fn slot(character: &Object, slot: u32) -> Option<Item> {
    match &character.body {
        Body::Character { character, .. } if (1..=SLOTS).contains(&slot) => Some(character.inventory.items[slot as usize - 1]),
        _ => None,
    }
}

/// The item in slot `slot` (1 to 10) of an inventory.
pub fn slot_of(bag: &Inventory, slot: u32) -> Option<Item> {
    bag.items.get((slot as usize).checked_sub(1)?).copied()
}

/// Event 38 `set_inventory_item` applied (`sub_140449380`): the slot gets
/// the item; the outfit slot also sets how the character looks. Slot 0 is
/// the original's unsent slot and is not kept here.
pub fn set_slot(object: &mut Object, slot: u32, item: Item) -> bool {
    let Body::Character { character, .. } = &mut object.body else { return false };
    if !(1..=SLOTS).contains(&slot) {
        return false;
    }
    character.inventory.items[slot as usize - 1] = item;
    if slot == OUTFIT_SLOT && (item.item == 0 || is_outfit(item.item)) {
        match outfit_mesh(item.item, character.visual.is_male) {
            Some(mesh) => character.visual.special_outfit_mesh = mesh,
            None => {
                character.visual.special_outfit_mesh = 0;
                character.is_parachute_open = false;
                character.is_parachute_active = false;
            }
        }
    }
    true
}

/// Event 39 `set_active_inventory_slot` applied (`sub_1405FCB20`).
pub fn set_active(object: &mut Object, slot: u32) {
    if let Body::Character { character, .. } = &mut object.body {
        if slot < 11 {
            character.inventory.active_item_index = slot as i32;
        }
    }
}

/// Event 40 `on_use_inventory_equipment` applied (v1.15.33
/// `sub_14063BB90`): the slot holds the item as its owner says, so that a
/// fire extinguisher sprays here too; a parachute opens or closes and a
/// flashlight goes on or off with its item. What it does for the
/// equipment sensors and a rope in the hand is the session's.
pub fn use_equipment(object: &mut Object, slot: u32, item: Item) -> bool {
    if !set_slot(object, slot, item) {
        return false;
    }
    if let Body::Character { character, .. } = &mut object.body {
        match item.item {
            PARACHUTE => {
                if item.is_active && !character.is_parachute_open {
                    character.parachute_factor = 0.0;
                }
                character.is_parachute_open = item.is_active;
            }
            FLASHLIGHT => character.is_flashlight = item.is_active,
            _ => {}
        }
    }
    true
}

/// The items of the outfit kind (type 3 in the game's table, entry +0x30):
/// those `sub_140449380` gives a look.
fn is_outfit(item: u32) -> bool {
    outfit_mesh(item, true).is_some()
}

/// The large items (type 1 in the game's table `0x140B18EE0`, 200 bytes a
/// row, `sub_1401E3E30`).
pub fn is_large(item: u32) -> bool {
    matches!(item, 6 | 8 | 11..=15 | 17..=19 | 21 | 23..=25 | 28 | 30..=32 | 34..=36 | 38 | 40 | 41 | 72 | 73 | 82..=148)
}

/// The `special_outfit_mesh` an outfit gives a man and a woman
/// (`sub_140449380`); `None` for an item that is no outfit it knows.
pub fn outfit_mesh(item: u32, is_male: bool) -> Option<u32> {
    let (male, female) = match item {
        1 => (1, 4),
        2 => (2, 5),
        3 => (3, 6),
        4 => (7, 8),
        5 => (9, 10),
        29 => (11, 12),
        77 => (13, 14),
        75 => (15, 16),
        74 => (17, 18),
        76 => (19, 22),
        78 => (21, 20),
        79 => (23, 24),
        80 => (25, 26),
        149 => (27, 28),
        _ => return None,
    };
    Some(if is_male { male } else { female })
}

/// Request 90 `damage_player`: health goes down by `amount`, with no
/// floor and no event (`c2s_requests.md` 3.5).
pub fn damage(object: &mut Object, amount: f32) -> Option<f32> {
    let Body::Character { vitals, .. } = &mut object.body else { return None };
    vitals.health -= amount;
    Some(vitals.health)
}

/// Event 100 `kill_character` applied (`sub_1405F8100`).
pub fn kill(object: &mut Object) {
    if let Body::Character { vitals, .. } = &mut object.body {
        vitals.health = 0.0;
    }
}

/// Event 99 `respawn_character` applied (`sub_1405F7E20`): the character
/// is whole again, and lets go of whatever it held on to.
pub fn respawned(object: &mut Object, position: [f64; 3]) {
    object.transform[12..15].copy_from_slice(&position);
    object.time_alive = 0;
    if let Body::Character { vitals, .. } = &mut object.body {
        vitals.debuffs = 0;
        vitals.health = RESPAWN_HEALTH;
        vitals.oxygen = 100.0;
        vitals.dryness = 100.0;
        vitals.radiation = 0.0;
        vitals.temperature = RESPAWN_TEMPERATURE;
        vitals.incapacitated_ticks = FULL_TICKS;
        vitals.attach = Default::default();
    }
}

/// Event 101 `recover_character` applied (`sub_1405F8250`): with `revive`
/// set, a character down with time left is brought back with a little
/// health; otherwise a living one has `amount` added to its health factor.
/// The original does either only for a character with a live entity,
/// which is taken to be every player's here (UNVERIFIED).
pub fn recover(object: &mut Object, amount: f32, revive: bool) {
    let Body::Character { vitals, .. } = &mut object.body else { return };
    if revive && vitals.health <= 0.0 && vitals.incapacitated_ticks > 0 {
        vitals.health = REVIVED_HEALTH;
        vitals.incapacitated_ticks = FULL_TICKS;
        object.time_alive = 0;
    } else if vitals.health > 0.0 {
        vitals.health_factor += amount;
    }
}

/// Event 103 `sync_character_health` applied (`sub_1405F9110`): what the
/// owner's client worked out for its character. Not for AI characters.
pub fn sync_health(object: &mut Object, damaged: bool, health: f32, incapacitated_ticks: u32, oxygen: f32, temperature: f32) {
    let Body::Character { vitals, character } = &mut object.body else { return };
    if character.is_ai {
        return;
    }
    vitals.damaged = damaged;
    vitals.health = health;
    vitals.incapacitated_ticks = incapacitated_ticks;
    vitals.oxygen = oxygen;
    vitals.temperature = temperature;
}

/// The character's health, for the log and the tests.
pub fn health(object: &Object) -> Option<f32> {
    match &object.body {
        Body::Character { vitals, .. } => Some(vitals.health),
        _ => None,
    }
}

/// An item as the game's item table and the holders have it.
pub fn to_core(item: Item) -> sw_core::item::Item {
    sw_core::item::Item {
        item: item.item as i32,
        oxygen: item.oxygen,
        uses: item.uses as i32,
        is_active: item.is_active,
        color: item.color,
        vehicle_inventory_id: item.vehicle_inventory_id as u32,
        is_surpressed: item.is_surpressed,
    }
}

/// An item as the character object has it.
pub fn from_core(item: sw_core::item::Item) -> Item {
    Item {
        item: item.item as u32,
        oxygen: item.oxygen,
        uses: item.uses as u32,
        is_active: item.is_active,
        color: item.color,
        vehicle_inventory_id: item.vehicle_inventory_id as i32,
        is_surpressed: item.is_surpressed,
    }
}

/// An item read from 22 bytes of a request.
pub fn read_item(bytes: &[u8]) -> Option<Item> {
    sw_core::item::Item::read(bytes).map(from_core)
}

/// Items whose switch survives being dropped or picked up (23 to 25);
/// every other item is switched off (`sub_140604400`, `sub_140604080`).
pub fn keeps_switch(item: u32) -> bool {
    (23..=25).contains(&item)
}

/// Fish, which go back into the water as fish when dropped (event 104),
/// not as an item (`sub_140604400`).
pub fn is_fish(item: u32) -> bool {
    (82..=148).contains(&item)
}

/// A dropped item lying in the world (`sub_140604400`): an object of type
/// 65 with the item, where it was let go, for 36000 ticks (item 28 lasts as
/// long as its uses say, which is not ported: UNVERIFIED), moving as it was
/// thrown. The original sets the velocity only when the object has a
/// physics body; it is set here always (UNVERIFIED).
pub fn dropped_item(id: i32, item: Item, transform: [f64; 16], velocity: [f32; 3]) -> Object {
    Object { lifespan: FULL_TICKS as i32, movable_velocity: velocity, ..Object::new(id, Body::Item(item), transform) }
}

/// The item a world object of type 65 or 66 carries, the only kinds that
/// can be picked up (`sub_140604080`).
pub fn carried_item(object: &mut Object) -> Option<&mut Item> {
    match &mut object.body {
        Body::Item(item) | Body::Bomb { item, .. } => Some(item),
        _ => None,
    }
}

/// Event 38 `set_inventory_item`: character, slot, item, and whether it
/// was equipped from the world (the original then plays a sound).
pub fn set_inventory_item(character: u32, slot: u32, item: &Item, equipped: bool) -> PoolItem {
    let mut body = Vec::with_capacity(31);
    body.extend(character.to_le_bytes());
    body.extend(slot.to_le_bytes());
    body.extend(to_core(*item).bytes());
    body.push(u8::from(equipped));
    PoolItem { type_id: 38, body }
}

/// Event 39 `set_active_inventory_slot`.
pub fn set_active_inventory_slot(character: u32, slot: u32) -> PoolItem {
    PoolItem { type_id: 39, body: [character.to_le_bytes(), slot.to_le_bytes()].concat() }
}

/// Event 40 `on_use_inventory_equipment`, as the server makes it when an
/// item is picked up or dropped: the last three numbers are 0.
pub fn on_use_inventory_equipment(character: u32, value: u32, item: &Item) -> PoolItem {
    let mut body = Vec::with_capacity(42);
    body.extend(character.to_le_bytes());
    body.extend(value.to_le_bytes());
    body.extend(to_core(*item).bytes());
    body.extend([0u8; 12]);
    PoolItem { type_id: 40, body }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sw_proto::object::translation;

    fn someone(is_male: bool) -> Object {
        Object::new_player(7, 1, 42, b"alice", [0.0; 3], is_male)
    }

    #[test]
    fn slots_one_to_ten_are_the_ten_items_of_the_object() {
        let mut c = someone(true);
        // What a new player carries: a flashlight in 2, binoculars in 3.
        assert_eq!((slot(&c, 2).unwrap().item, slot(&c, 3).unwrap().item), (15, 6));
        assert_eq!((slot(&c, 0), slot(&c, 11)), (None, None));
        let pistol = Item { item: 35, uses: 17, ..Item::EMPTY };
        assert!(set_slot(&mut c, 4, pistol));
        assert!(!set_slot(&mut c, 0, pistol) && !set_slot(&mut c, 11, pistol));
        let Body::Character { character, .. } = &c.body else { panic!() };
        assert_eq!(character.inventory.items[3], pistol);
        set_active(&mut c, 4);
        set_active(&mut c, 11);
        let Body::Character { character, .. } = &c.body else { panic!() };
        assert_eq!(character.inventory.active_item_index, 4);
    }

    #[test]
    fn an_outfit_changes_the_looks_by_whether_the_character_is_a_man() {
        let look = |c: &Object| match &c.body {
            Body::Character { character, .. } => character.visual.special_outfit_mesh,
            _ => panic!(),
        };
        let (mut man, mut woman) = (someone(true), someone(false));
        set_slot(&mut man, OUTFIT_SLOT, Item { item: 4, ..Item::EMPTY });
        set_slot(&mut woman, OUTFIT_SLOT, Item { item: 78, ..Item::EMPTY });
        assert_eq!((look(&man), look(&woman)), (7, 20));
        // Taken off: no outfit, and no parachute.
        if let Body::Character { character, .. } = &mut man.body {
            character.is_parachute_open = true;
        }
        set_slot(&mut man, OUTFIT_SLOT, Item::EMPTY);
        let Body::Character { character, .. } = &man.body else { panic!() };
        assert_eq!((character.visual.special_outfit_mesh, character.is_parachute_open), (0, false));
        // In another slot an outfit is just carried.
        set_slot(&mut woman, 5, Item { item: 1, ..Item::EMPTY });
        assert_eq!(look(&woman), 20);
    }

    #[test]
    fn health_goes_down_to_death_and_comes_back_whole() {
        let mut c = someone(true);
        assert_eq!(damage(&mut c, 30.0), Some(70.0));
        assert_eq!(damage(&mut c, 80.0), Some(-10.0));
        kill(&mut c);
        assert_eq!(health(&c), Some(0.0));
        // Revived by a friend: a little health.
        recover(&mut c, 5.0, true);
        assert_eq!(health(&c), Some(REVIVED_HEALTH));
        recover(&mut c, 5.0, false);
        let Body::Character { vitals, .. } = &c.body else { panic!() };
        assert_eq!(vitals.health_factor, 5.0);
        sync_health(&mut c, true, 55.0, 100, 40.0, 3.0);
        let Body::Character { vitals, .. } = &c.body else { panic!() };
        assert_eq!((vitals.damaged, vitals.health, vitals.incapacitated_ticks, vitals.oxygen, vitals.temperature), (true, 55.0, 100, 40.0, 3.0));
        respawned(&mut c, [1.0, 2.0, 3.0]);
        let Body::Character { vitals, .. } = &c.body else { panic!() };
        assert_eq!((vitals.health, vitals.oxygen, vitals.temperature, vitals.incapacitated_ticks), (100.0, 100.0, 15.0, 36000));
        assert_eq!(c.position(), [1.0, 2.0, 3.0]);
    }

    #[test]
    fn events_have_the_sizes_their_serializers_read() {
        let item = Item { item: 35, ..Item::EMPTY };
        assert_eq!(set_inventory_item(1, 2, &item, true).body.len(), 31);
        assert_eq!(set_active_inventory_slot(1, 2).body.len(), 8);
        assert_eq!(on_use_inventory_equipment(1, 2, &item).body.len(), 42);
        let dropped = dropped_item(9, item, translation([1.0, 2.0, 3.0]), [0.0, 1.0, 0.0]);
        let back = Object::decode(&dropped.encode().unwrap()).unwrap();
        assert_eq!((back.kind(), back.lifespan, back.body), (65, 36000, Body::Item(item)));
        assert_eq!(from_core(to_core(item)), item);
    }
}
