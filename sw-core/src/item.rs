//! Equipment: what the game's items start with, and what happens when a
//! player takes one out of a holder on a vehicle or puts one back
//! (`reference/notes/vehicle_slots.md`).
//!
//! A holder of equipment (class 32, `inventory_equipment_*`, the outfit
//! lockers) keeps its item in the vehicle's state, 22 bytes
//! (`item_data`, `sub_14074F6D0`), and nowhere else: the text form of a
//! vehicle has no place for it. A new holder is filled from its
//! definition's `inventory_default_item` with what that item starts with
//! - its uses (rounds, flares, the charges of a first aid kit) and its
//! charge (a battery, the extinguisher's foam) - by `sub_1402A9230`, from
//! the game's table of items at 0x140AB7660 (155 entries of 200 bytes,
//! built by the static initialiser `sub_140001100` through
//! `sub_1401931E0`). That table is [`kind`].

/// What an item of one kind starts with, and how many fit in one slot.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ItemKind {
    /// What a new one has for uses (entry +64).
    pub uses: i32,
    /// How many of it a slot holds when it is a stack - ammunition,
    /// flares - and 0 when it is no stack (entry +68).
    pub stack: i32,
    /// What a new one has for charge (entry +72), the `oxygen` of the item.
    pub charge: f32,
}

/// The game's items by id, read from the original's initialiser
/// (`sub_140001100`, the 155 calls of `sub_1401931E0`: its 5th, 6th and
/// 7th arguments). Uses, stack, charge.
const KINDS: [(i32, i32, f32); 155] = [
    (0, 0, 0.0), (0, 0, 100.0), (0, 0, 0.0), (0, 0, 100.0), (1, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0),
    (0, 0, 0.0), (4, 0, 100.0), (0, 0, 9.0), (4, 4, 0.0), (4, 4, 0.0), (1, 0, 0.0), (4, 4, 0.0), (0, 0, 100.0),
    (0, 0, 0.0), (0, 0, 100.0), (0, 0, 100.0), (-1, 0, 100.0), (0, 0, 100.0), (0, 0, 100.0), (0, 0, 0.0),
    (0, 0, 100.0), (0, 0, 100.0), (0, 0, 100.0), (0, 0, 250.0), (0, 0, 400.0), (0, 0, 0.0), (0, 0, 0.0),
    (0, 0, 100.0), (1, 0, 0.0), (0, 0, 0.0), (1, 0, 0.0), (8, 8, 0.0), (17, 0, 0.0), (17, 17, 0.0), (40, 0, 0.0),
    (40, 40, 0.0), (30, 0, 0.0), (30, 30, 0.0), (1, 1, 0.0), (100, 100, 0.0), (100, 100, 0.0), (100, 100, 0.0),
    (100, 100, 0.0), (100, 100, 0.0), (50, 50, 0.0), (50, 50, 0.0), (50, 50, 0.0), (50, 50, 0.0), (50, 50, 0.0),
    (25, 25, 0.0), (25, 25, 0.0), (25, 25, 0.0), (25, 25, 0.0), (25, 25, 0.0), (10, 10, 0.0), (10, 10, 0.0),
    (10, 10, 0.0), (10, 10, 0.0), (10, 10, 0.0), (1, 0, 0.0), (1, 0, 0.0), (1, 0, 0.0), (1, 0, 0.0), (1, 0, 0.0),
    (1, 0, 0.0), (1, 0, 0.0), (1, 0, 0.0), (1, 0, 0.0), (1, 0, 0.0), (12, 12, 0.0), (0, 0, 0.0), (0, 0, 0.0),
    (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 100.0), (0, 0, 100.0), (0, 0, 0.0), (0, 0, 0.0),
    (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0),
    (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0),
    (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0),
    (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0),
    (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0),
    (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0),
    (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0),
    (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0),
    (0, 0, 0.0), (0, 0, 0.0), (0, 0, 100.0), (400, 400, 0.0), (400, 400, 0.0), (400, 400, 0.0), (400, 400, 0.0),
    (400, 400, 0.0),
];

/// What an item of the kind `item` starts with; nothing for an id the
/// game does not have.
pub fn kind(item: i32) -> Option<ItemKind> {
    let (uses, stack, charge) = *KINDS.get(usize::try_from(item).ok()?)?;
    Some(ItemKind { uses, stack, charge })
}

/// The slot kind of each item (entry +0x30 of the table, the 4th argument
/// of `sub_1401931E0` in `sub_140001100`, read from the 1.15.27 binary):
/// 1 small (slots 2 to 9), 2 large (slot 1), 3 outfit (slot 10), 0 none.
const SLOT_KINDS: [u8; 155] = [
    0, 3, 3, 3, 3, 3, 1, 2, 1, 2, 2, 1, 1, 1, 1, 1, 2, 1, 1, 1, 2, 1, 2, 1, 1, 1, 2, 2, 1, 3, 1, 1, 1, 2, 1, 1, 1, 2, 1,
    2, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 1, 1, 3, 3, 3, 3,
    3, 3, 3, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 3, 2, 2, 2, 2, 2,
];

/// The slot kind of an item (`qword_140AB7690[25 * item]`); nothing for an
/// id the game does not have.
pub fn slot_kind(item: u32) -> Option<u8> {
    SLOT_KINDS.get(item as usize).copied()
}

/// The bytes an item takes, in a vehicle's state and in events.
pub const ITEM_LEN: usize = 22;

/// An item as a holder or a character's slot has it (`sub_14074F6D0`):
/// the order of its fields is that of its 22 bytes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Item {
    /// Its kind; 0 is none.
    pub item: i32,
    /// Its charge.
    pub oxygen: f32,
    pub uses: i32,
    pub is_active: bool,
    pub color: [u8; 4],
    pub vehicle_inventory_id: u32,
    /// Spelled as in the original.
    pub is_surpressed: bool,
}

impl Item {
    /// What an emptied slot has (`sub_1405F4A30`: everything 0 but the
    /// colour, which is white).
    pub const EMPTY: Item =
        Item { item: 0, oxygen: 0.0, uses: 0, is_active: false, color: [255; 4], vehicle_inventory_id: 0, is_surpressed: false };

    /// A new item of a kind, in a holder of the colour `color`, as
    /// `sub_1402A9230` fills a holder.
    pub fn new(item: i32, color: [u8; 4]) -> Item {
        let kind = kind(item).unwrap_or(ItemKind { uses: 0, stack: 0, charge: 0.0 });
        Item { item, oxygen: kind.charge, uses: kind.uses, is_active: false, color, vehicle_inventory_id: 0, is_surpressed: false }
    }

    pub fn read(bytes: &[u8]) -> Option<Item> {
        let b: &[u8; ITEM_LEN] = bytes.get(..ITEM_LEN)?.try_into().ok()?;
        let word = |at: usize| [b[at], b[at + 1], b[at + 2], b[at + 3]];
        Some(Item {
            item: i32::from_le_bytes(word(0)),
            oxygen: f32::from_le_bytes(word(4)),
            uses: i32::from_le_bytes(word(8)),
            is_active: b[12] != 0,
            color: word(13),
            vehicle_inventory_id: u32::from_le_bytes(word(17)),
            is_surpressed: b[21] != 0,
        })
    }

    pub fn bytes(&self) -> [u8; ITEM_LEN] {
        let mut b = [0u8; ITEM_LEN];
        b[0..4].copy_from_slice(&self.item.to_le_bytes());
        b[4..8].copy_from_slice(&self.oxygen.to_le_bytes());
        b[8..12].copy_from_slice(&self.uses.to_le_bytes());
        b[12] = u8::from(self.is_active);
        b[13..17].copy_from_slice(&self.color);
        b[17..21].copy_from_slice(&self.vehicle_inventory_id.to_le_bytes());
        b[21] = u8::from(self.is_surpressed);
        b
    }
}

/// What a holder has after a player used it with `carried` in the slot
/// they had out (event 32 `use_vehicle_inventory`, as every peer applies
/// it: `sub_1405F4A30`):
///
/// * an empty hand takes the holder's item, and the holder is empty;
/// * an item put into an empty holder stays there, switched off;
/// * an item of the same kind as the holder's that comes in stacks
///   (ammunition) takes from the holder's what fills the hand's stack, and
///   a holder whose stack runs out is empty;
/// * anything else changes nothing.
///
/// Returns what the holder then has, or `None` when it is unchanged.
pub fn used(holder: Item, carried: Item) -> Option<Item> {
    match (holder.item, carried.item) {
        (0, 0) => None,
        (_, 0) => Some(Item::EMPTY),
        (0, _) => Some(Item { is_active: false, ..carried }),
        (held, carrying) if held == carrying => {
            let stack = kind(held).map_or(0, |k| k.stack);
            if stack <= 0 {
                return None;
            }
            // (One at a time in the original; a client may say it has -2^31.)
            let mut holder = holder;
            let room = i64::from(stack) - i64::from(carried.uses);
            holder.uses -= room.clamp(0, i64::from(holder.uses.max(0))) as i32;
            Some(if holder.uses <= 0 { Item::EMPTY } else { holder })
        }
        _ => None,
    }
}

/// Seconds an empty item takes to charge in a holder (entry +76, the 8th
/// argument of `sub_1401931E0` in `sub_140001100`; 0 for the 139 kinds
/// that do not charge).
pub fn charge_time(item: i32) -> f32 {
    match item {
        1 => 150.0,
        3 | 19 | 30 | 79 | 149 => 600.0,
        9 => 300.0,
        15 => 1500.0,
        17 => 1200.0,
        18 => 30.0,
        20 | 21 | 23 | 24 | 25 => 3000.0,
        80 => 800.0,
        _ => 0.0,
    }
}

/// The kinds a holder fills from the fluid it is piped to instead of from
/// electricity (`sub_1402A94D0`: 1, 3, 79, 80, 149).
pub fn fills_from_fluid(item: i32) -> bool {
    matches!(item, 1 | 3 | 79 | 80 | 149)
}

/// Class 32's oxygen buffer has capacity 0.00033333333 units
/// (sub_1402A93C0, component+496). Its tick draws only fluid 10 from
/// the connected island (sub_1402A94D0).
pub const HOLDER_OXYGEN_BUFFER: f32 = f32::from_bits(967_754_558);

/// The fluid part of class 32's tick. The caller first moves gas into
/// `buffer` with sub_1402015F0. One charge unit then consumes 1/60
/// of one fluid unit, at most 0.01 charge per tick.
pub fn holder_fluid_charge(holder: &mut Item, buffer: &mut crate::fluid::Volume) {
    let maximum = kind(holder.item).map_or(0.0, |entry| entry.charge);
    let mut gain = 0.009_999_999_8_f32;
    if maximum - holder.oxygen <= gain {
        gain = maximum - holder.oxygen;
    }
    if gain <= 0.0 {
        gain = 0.0;
    }
    let available = buffer.vol[crate::fluid::OXYGEN] * 60.0;
    if available <= gain {
        gain = available;
    }
    if gain > 0.0 {
        let used = gain / 60.0;
        holder.oxygen += gain;
        buffer.vol[crate::fluid::OXYGEN] -= used;
        buffer.total -= used;
    }
}

/// One tick of an undamaged holder of equipment (class 32, vt+856
/// `sub_1402A94D0`), for the kinds that charge from electricity.
/// `powered` is asked only when the item wants charge; it is the
/// original's `infinite_batteries || consume(electric, 0.01) > 0.01`.
/// `rate` is the rate of the world's clock, the integer the manager tick
/// hands every component (v1.15.33 `sub_1402FDDB0`, 11th argument;
/// `sub_140547AD0` gives `world+766160`): 1, or 400 while everybody
/// sleeps.
///
/// * kind 9 that is full and has fewer uses than a new one gains a use
///   and is emptied;
/// * a kind with a charge time, not full: `oxygen += charge / time * rate
///   / 60`, at most its charge, while powered;
/// * kind 4 always has one use (also when damaged).
///
/// A damaged holder (comp+8 != 0) does nothing else (0x1402A94ED: `jnz`
/// to 0x1402A97D5). The fluid kinds ([`fills_from_fluid`]) are left to
/// the fluids.
pub fn holder_tick(holder: &mut Item, damaged: bool, powered: impl FnOnce() -> bool, rate: i32) {
    let k = kind(holder.item).unwrap_or(ItemKind { uses: 0, stack: 0, charge: 0.0 });
    if !damaged && !fills_from_fluid(holder.item) {
        if holder.item == 9 && holder.oxygen >= k.charge && holder.uses < k.uses {
            holder.uses += 1;
            holder.oxygen = 0.0;
        }
        let time = charge_time(holder.item);
        if time > 0.0 && k.charge > holder.oxygen && powered() {
            let gain = k.charge / time * rate as f32 * 0.016_666_668;
            holder.oxygen = k.charge.min(gain + holder.oxygen);
        }
    }
    if holder.item == 4 {
        holder.uses = 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `sub_1402A94D0`: a flashlight (15, 100 in 1500 s) charges while
    /// powered and stops full; kind 9 turns a full charge into a use.
    #[test]
    fn holders_charge_their_items_from_electricity() {
        let mut light = Item { oxygen: 0.0, ..Item::new(15, [255; 4]) };
        holder_tick(&mut light, false, || true, 1);
        assert!((light.oxygen - 100.0 / 1500.0 / 60.0).abs() < 1e-7);
        holder_tick(&mut light, false, || false, 1);
        assert!((light.oxygen - 100.0 / 1500.0 / 60.0).abs() < 1e-7);
        for _ in 0..1500 * 60 + 10 {
            holder_tick(&mut light, false, || true, 1);
        }
        assert_eq!(light.oxygen, 100.0);
        let mut asked = false;
        holder_tick(&mut light, false, || { asked = true; true }, 1);
        assert!(!asked, "a full one asks for no power");
        // Nine: four uses when new; one spent and the charge full again
        // gives it back.
        let mut nine = Item { uses: 3, oxygen: 100.0, ..Item::new(9, [255; 4]) };
        holder_tick(&mut nine, false, || true, 1);
        assert_eq!(nine.uses, 4);
        assert!((nine.oxygen - 100.0 / 300.0 / 60.0).abs() < 1e-6);
        // Fluid kinds and kinds without a charge time are left alone; 4
        // has one use.
        let mut tank = Item { oxygen: 0.0, ..Item::new(1, [255; 4]) };
        holder_tick(&mut tank, false, || true, 1);
        assert_eq!(tank.oxygen, 0.0);
        let mut four = Item { uses: 0, ..Item::new(4, [255; 4]) };
        holder_tick(&mut four, false, || true, 1);
        assert_eq!(four.uses, 1);
        // A damaged holder charges nothing and asks for no power; a 4 in
        // it still has its use (0x1402A94ED, 0x1402A97D5).
        let mut light = Item { oxygen: 0.0, ..Item::new(15, [255; 4]) };
        let mut asked = false;
        holder_tick(&mut light, true, || { asked = true; true }, 1);
        assert!(light.oxygen == 0.0 && !asked);
        let mut four = Item { uses: 0, ..Item::new(4, [255; 4]) };
        holder_tick(&mut four, true, || true, 1);
        assert_eq!(four.uses, 1);
    }

    #[test]
    fn items_start_with_what_the_games_table_says() {
        // The extinguisher's foam, as the original's state of the tractor
        // has it; a flashlight's battery; a pistol's magazine; a hose
        // has nothing to count.
        assert_eq!(kind(10), Some(ItemKind { uses: 0, stack: 0, charge: 9.0 }));
        assert_eq!(kind(15).map(|k| k.charge), Some(100.0));
        assert_eq!(kind(35).map(|k| (k.uses, k.stack)), Some((17, 0)));
        assert_eq!(kind(36).map(|k| (k.uses, k.stack)), Some((17, 17)));
        assert_eq!(kind(16), Some(ItemKind { uses: 0, stack: 0, charge: 0.0 }));
        assert_eq!((kind(154).is_some(), kind(155), kind(-1)), (true, None, None));
        let new = Item::new(10, [0xE1, 0xE1, 0xE1, 255]);
        assert_eq!((new.item, new.oxygen, new.uses, new.color), (10, 9.0, 0, [0xE1, 0xE1, 0xE1, 255]));
        assert_eq!(Item::read(&new.bytes()), Some(new));
        assert_eq!(Item::read(&Item::EMPTY.bytes()[..21]), None);
    }

    #[test]
    fn taking_and_putting_back_moves_the_item_and_never_makes_two() {
        let extinguisher = Item::new(10, [1, 2, 3, 255]);
        // Taken: the holder is empty.
        assert_eq!(used(extinguisher, Item::EMPTY), Some(Item::EMPTY));
        // Put back, half used and still switched on: as it came, off.
        let half = Item { oxygen: 4.5, is_active: true, ..extinguisher };
        assert_eq!(used(Item::EMPTY, half), Some(Item { is_active: false, ..half }));
        // Into a full holder, or with nothing either side: nothing.
        assert_eq!(used(extinguisher, Item::new(15, [255; 4])), None);
        assert_eq!(used(extinguisher, extinguisher), None);
        assert_eq!(used(Item::EMPTY, Item::EMPTY), None);
        // Ammunition tops the hand up from the holder.
        let box_of = |uses| Item { uses, ..Item::new(36, [255; 4]) };
        assert_eq!(used(box_of(17), box_of(10)), Some(box_of(10)));
        assert_eq!(used(box_of(5), box_of(10)), Some(Item::EMPTY));
        assert_eq!(used(box_of(5), box_of(17)), Some(box_of(5)));
        // What no game's client has, and no billions of steps for it.
        assert_eq!(used(box_of(i32::MAX), box_of(i32::MIN)), Some(Item::EMPTY));
        assert_eq!(used(box_of(i32::MAX), box_of(-1)), Some(box_of(i32::MAX - 18)));
        assert_eq!(used(box_of(-3), box_of(1)), Some(Item::EMPTY));
    }
}
