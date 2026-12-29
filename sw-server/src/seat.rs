//! Who holds which keys down, and who sits where.
//!
//! A client never says "drive": it says which keys its player holds
//! (requests 1, 100, 101 and 102) and, once, which seat its character
//! sat down in (request 12) or got up from (13). The original's request
//! handler only passes these on as events ([`crate::relay`]); it is its
//! own handling of those events, as one more player of the game, that
//! writes the keys into the character's *input block* and puts the
//! character into the seat - and its character tick that then copies the
//! block into the seat every tick (`reference/notes/drive_chain.md`, 1;
//! events 7, 166, 167, 168, 20 and 21 in `sub_1406A2AD0`).
//!
//! This keeps the same two things for a server that drives vehicles
//! itself: an input block for each character ([`Seats::input`]), and the
//! list of characters that sit ([`Seats::attach`], [`Seats::detach`]).
//! The vehicle's logic is to feed each seat from its occupant's block
//! every tick (`sw_core::drive::seat::feed`). Both lists are short - one
//! entry a player - and are gone through, not looked up in.

use sw_core::drive::seat::InputBlock;

/// The requests that write an input block.
pub const SET_INPUT: u32 = 1;
pub const SET_INPUT_BUTTONS: u32 = 100;
pub const SET_INPUT_AXIS: u32 = 101;
pub const SET_INPUT_MOVE: u32 = 102;
/// The requests that seat a character and make it get up.
pub const ATTACH_TO_SEAT: u32 = 12;
pub const DETACH_FROM_SEAT: u32 = 13;

fn u32_at(body: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(body[at..at + 4].try_into().expect("four bytes"))
}

fn u64_at(body: &[u8], at: usize) -> u64 {
    u64::from_le_bytes(body[at..at + 8].try_into().expect("eight bytes"))
}

fn f32_at(body: &[u8], at: usize) -> f32 {
    f32::from_bits(u32_at(body, at))
}

/// Writes what one of the four input requests carries into a block, as
/// the original's handlers of events 7, 166, 167 and 168 do. Returns
/// whether the request was one of them and whole.
///
/// * 1 `set_input`: the whole block, 65 bytes as it travels - the two
///   button words, the walking stick, the look, the analog flag, the
///   eight axes - and four bytes that nothing reads.
/// * 100 `set_input_buttons`: the two button words.
/// * 101 `set_input_axis`: one axis, by its index; an index of 8 or more
///   writes nothing.
/// * 102 `set_input_move`: the walking stick and the look.
pub fn write(block: &mut InputBlock, type_id: u32, body: &[u8]) -> bool {
    match type_id {
        SET_INPUT if body.len() >= 65 => {
            block.buttons = [u64_at(body, 0), u64_at(body, 8)];
            block.stick = [f32_at(body, 16), f32_at(body, 20)];
            block.look = [f32_at(body, 24), f32_at(body, 28)];
            block.analog = body[32] == 1;
            for (i, axis) in block.axes.iter_mut().enumerate() {
                *axis = f32_at(body, 33 + 4 * i);
            }
        }
        SET_INPUT_BUTTONS if body.len() >= 16 => block.buttons = [u64_at(body, 0), u64_at(body, 8)],
        SET_INPUT_AXIS if body.len() >= 5 => {
            if let Some(axis) = block.axes.get_mut(usize::from(body[0])) {
                *axis = f32_at(body, 1);
            }
        }
        SET_INPUT_MOVE if body.len() >= 16 => {
            block.stick = [f32_at(body, 0), f32_at(body, 4)];
            block.look = [f32_at(body, 8), f32_at(body, 12)];
        }
        _ => return false,
    }
    true
}

/// A seat, as requests name it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SeatPlace {
    pub vehicle: u32,
    /// Index of the body in the vehicle.
    pub body: u32,
    /// Where the seat's component is in the body's grid.
    pub voxel: [i32; 3],
}

impl SeatPlace {
    /// As an object says that it sits there.
    pub fn attachment(self) -> sw_proto::object::VehicleAttachment {
        sw_proto::object::VehicleAttachment { vehicle_id: self.vehicle as i32, body_index: self.body as i32, voxel_position: self.voxel, is_attached: true }
    }
}

/// What request 12 `attach_character_to_seat` carries: the character's
/// object id and the seat. Nothing about the sender: the original seats
/// whichever character is named, and tests no distance.
pub fn attach_request(body: &[u8]) -> Option<(u32, SeatPlace)> {
    (body.len() >= 24).then(|| {
        let voxel = [12, 16, 20].map(|at| u32_at(body, at) as i32);
        (u32_at(body, 0), SeatPlace { vehicle: u32_at(body, 4), body: u32_at(body, 8), voxel })
    })
}

/// What request 13 `detach_character_from_seat` carries: the character's
/// object id.
pub fn detach_request(body: &[u8]) -> Option<u32> {
    (body.len() >= 4).then(|| u32_at(body, 0))
}

/// A character in a seat.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sitting {
    /// The character's object id.
    pub character: u32,
    pub place: SeatPlace,
    /// What the vehicle's logic knows the seat as - whatever was given
    /// when the character sat down - so that the seat need not be looked
    /// for each tick.
    pub seat: u32,
}

impl Sitting {
    /// The body of the request 12 that seats it there.
    pub fn request(&self) -> Vec<u8> {
        let [x, y, z] = self.place.voxel;
        [self.character as i32, self.place.vehicle as i32, self.place.body as i32, x, y, z].map(i32::to_le_bytes).concat()
    }
}

/// What became of an attempt to sit down.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Attached {
    /// The character sits. If it sat somewhere before - in the same seat,
    /// even - it got up from there first (`sub_14044A400`): that seat's
    /// inputs are to be let go (`SeatState::leave`).
    Seated { left: Option<Sitting> },
    /// Somebody else sits there (`sub_140449740` refuses): nothing
    /// changed.
    Taken { by: u32 },
}

/// The input blocks of the characters, and who sits where.
#[derive(Debug, Clone, Default)]
pub struct Seats {
    /// By character object id.
    blocks: Vec<(u32, InputBlock)>,
    sitting: Vec<Sitting>,
}

impl Seats {
    pub fn new() -> Seats {
        Seats::default()
    }

    /// Takes one of the input requests of the player whose character is
    /// `character`; see [`write`]. The original keeps the block in the
    /// character, so a player without one has nothing written.
    pub fn input(&mut self, character: u32, type_id: u32, body: &[u8]) -> bool {
        let at = match self.blocks.iter().position(|(id, _)| *id == character) {
            Some(at) => at,
            None => {
                if !matches!(type_id, SET_INPUT | SET_INPUT_BUTTONS | SET_INPUT_AXIS | SET_INPUT_MOVE) {
                    return false;
                }
                self.blocks.push((character, InputBlock::default()));
                self.blocks.len() - 1
            }
        };
        write(&mut self.blocks[at].1, type_id, body)
    }

    /// What a character's player holds down; `None` for a character
    /// nothing was ever sent for - an empty block.
    pub fn block(&self, character: u32) -> Option<&InputBlock> {
        self.blocks.iter().find(|(id, _)| *id == character).map(|(_, block)| block)
    }

    /// Seats a character (event 20; `sub_1405F57E0`, `sub_140449740`).
    /// That the vehicle is there, has that body and has a seat at that
    /// voxel is for the caller to see to, who gives the seat as its
    /// logic knows it.
    pub fn attach(&mut self, character: u32, place: SeatPlace, seat: u32) -> Attached {
        if let Some(other) = self.sitting.iter().find(|s| s.place == place && s.character != character) {
            return Attached::Taken { by: other.character };
        }
        let left = self.detach(character);
        self.sitting.push(Sitting { character, place, seat });
        // Sitting down, a character looks straight ahead until its player
        // moves the view (`entity+0x2368..` are cleared).
        if let Some((_, block)) = self.blocks.iter_mut().find(|(id, _)| *id == character) {
            block.look = [0.0; 2];
        }
        Attached::Seated { left }
    }

    /// Makes a character get up (event 21; `sub_14044A400`). Returns
    /// where it sat: that seat's inputs are to be let go.
    pub fn detach(&mut self, character: u32) -> Option<Sitting> {
        let at = self.sitting.iter().position(|s| s.character == character)?;
        Some(self.sitting.swap_remove(at))
    }

    /// The characters that sit, each with its seat: what the tick goes
    /// through to feed the seats.
    pub fn sitting(&self) -> &[Sitting] {
        &self.sitting
    }

    pub fn seat_of(&self, character: u32) -> Option<&Sitting> {
        self.sitting.iter().find(|s| s.character == character)
    }

    pub fn occupant(&self, place: SeatPlace) -> Option<u32> {
        self.sitting.iter().find(|s| s.place == place).map(|s| s.character)
    }

    /// A character is gone: its block with it. Returns where it sat.
    pub fn forget_character(&mut self, character: u32) -> Option<Sitting> {
        self.blocks.retain(|(id, _)| *id != character);
        self.detach(character)
    }

    /// A character's player is gone: nothing is held down any more.
    pub fn release(&mut self, character: u32) {
        if let Some((_, block)) = self.blocks.iter_mut().find(|(id, _)| *id == character) {
            *block = InputBlock::default();
        }
    }

    /// A vehicle is gone: nobody sits in it any more.
    pub fn forget_vehicle(&mut self, vehicle: u32) {
        self.sitting.retain(|s| s.place.vehicle != vehicle);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sw_core::drive::seat::{button, feed, SeatInput};
    use sw_proto::request::{layout, Part};

    /// The body of request 1 as a client builds it.
    fn whole(buttons: [u64; 2], stick: [f32; 2], look: [f32; 2], analog: bool, axes: [f32; 8]) -> Vec<u8> {
        let mut body = Vec::new();
        buttons.iter().for_each(|word| body.extend(word.to_le_bytes()));
        stick.iter().chain(&look).for_each(|v| body.extend(v.to_le_bytes()));
        body.push(u8::from(analog));
        axes.iter().for_each(|v| body.extend(v.to_le_bytes()));
        body.extend(0u32.to_le_bytes());
        body
    }

    #[test]
    fn the_bodies_are_as_long_as_the_catalog_has_them() {
        let length = |request| match layout(request).unwrap().1 {
            [Part::Fixed(n)] => *n,
            other => panic!("request {request}: {other:?}"),
        };
        assert_eq!(whole([0; 2], [0.0; 2], [0.0; 2], false, [0.0; 8]).len(), length(SET_INPUT));
        assert_eq!((length(SET_INPUT_BUTTONS), length(SET_INPUT_AXIS), length(SET_INPUT_MOVE)), (16, 5, 16));
        assert_eq!((length(ATTACH_TO_SEAT), length(DETACH_FROM_SEAT)), (24, 4));
    }

    #[test]
    fn requests_write_the_input_block() {
        let mut block = InputBlock::default();
        // Buttons: W and hotkey 1.
        let w = button::UP | 1 << button::HOTKEY_SHIFT;
        let body: Vec<u8> = [w.to_le_bytes(), 7u64.to_le_bytes()].concat();
        assert!(write(&mut block, SET_INPUT_BUTTONS, &body));
        assert_eq!(block.buttons, [w, 7]);
        // One axis: number 2, 1.0 - the bytes a client was seen to send.
        assert!(write(&mut block, SET_INPUT_AXIS, &[2, 0, 0, 0x80, 0x3f]));
        assert_eq!(block.axes, [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        // An axis that is not there is taken and writes nothing.
        assert!(write(&mut block, SET_INPUT_AXIS, &[8, 0, 0, 0x80, 0x3f]));
        assert_eq!(block.axes.iter().sum::<f32>(), 1.0);
        // The walking stick and the look.
        let body: Vec<u8> = [0.5f32, -0.25, 1.5, -0.5].iter().flat_map(|v| v.to_le_bytes()).collect();
        assert!(write(&mut block, SET_INPUT_MOVE, &body));
        assert_eq!((block.stick, block.look, block.buttons[0], block.analog), ([0.5, -0.25], [1.5, -0.5], w, false));
        // The whole block, every field.
        let axes = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8];
        let body = whole([button::LEFT, 9], [1.0, 2.0], [3.0, 4.0], true, axes);
        assert!(write(&mut block, SET_INPUT, &body));
        assert_eq!(block, InputBlock { buttons: [button::LEFT, 9], axes, stick: [1.0, 2.0], look: [3.0, 4.0], analog: true });
        // Only a byte of exactly 1 sets the analog flag.
        let mut odd = body.clone();
        odd[32] = 2;
        write(&mut block, SET_INPUT, &odd);
        assert!(!block.analog);
        // What is cut short or another request changes nothing.
        let before = block;
        assert!(!write(&mut block, SET_INPUT, &body[..64]));
        assert!(!write(&mut block, SET_INPUT_BUTTONS, &[0; 15]));
        assert!(!write(&mut block, SET_INPUT_AXIS, &[1, 0, 0, 0]));
        assert!(!write(&mut block, SET_INPUT_MOVE, &[0; 3]));
        assert!(!write(&mut block, 47, &[0; 56]));
        assert_eq!(block, before);
    }

    #[test]
    fn seat_requests_name_a_character_and_a_seat() {
        let mut body = Vec::new();
        for word in [3136u32, 9, 1, -2i32 as u32, 5, 12] {
            body.extend(word.to_le_bytes());
        }
        let place = SeatPlace { vehicle: 9, body: 1, voxel: [-2, 5, 12] };
        assert_eq!(attach_request(&body), Some((3136, place)));
        assert_eq!(attach_request(&body[..23]), None);
        assert_eq!(detach_request(&3136u32.to_le_bytes()), Some(3136));
        assert_eq!(detach_request(&[1, 2, 3]), None);
    }

    #[test]
    fn a_seat_holds_one_character_and_a_character_one_seat() {
        let driver = SeatPlace { vehicle: 9, body: 0, voxel: [0, 2, 3] };
        let passenger = SeatPlace { vehicle: 9, body: 0, voxel: [2, 2, 3] };
        let mut seats = Seats::new();
        assert_eq!(seats.attach(100, driver, 4), Attached::Seated { left: None });
        assert_eq!((seats.occupant(driver), seats.occupant(passenger)), (Some(100), None));
        // Taken: the other one stays where it is.
        assert_eq!(seats.attach(200, driver, 4), Attached::Taken { by: 100 });
        assert_eq!(seats.seat_of(200), None);
        assert_eq!(seats.attach(200, passenger, 5), Attached::Seated { left: None });
        // Changing seats, a character gets up from the old one first.
        let other = SeatPlace { vehicle: 12, body: 2, voxel: [0, 0, 0] };
        let was = Sitting { character: 100, place: driver, seat: 4 };
        assert_eq!(seats.attach(100, other, 0), Attached::Seated { left: Some(was) });
        assert_eq!((seats.occupant(driver), seats.occupant(other)), (None, Some(100)));
        // Sitting down again where it sits is getting up and sitting down.
        let again = Sitting { character: 200, place: passenger, seat: 5 };
        assert_eq!(seats.attach(200, passenger, 5), Attached::Seated { left: Some(again) });
        assert_eq!(seats.sitting().len(), 2);
        // Getting up, once.
        assert_eq!(seats.detach(200), Some(again));
        assert_eq!(seats.detach(200), None);
        // A vehicle that is gone seats nobody; a character that is gone
        // sits nowhere and holds nothing.
        seats.attach(200, driver, 4);
        seats.forget_vehicle(9);
        assert_eq!((seats.seat_of(200), seats.seat_of(100).map(|s| s.place)), (None, Some(other)));
        assert!(seats.input(100, SET_INPUT_BUTTONS, &[1; 16]));
        assert_eq!(seats.forget_character(100).map(|s| s.place), Some(other));
        assert!(seats.block(100).is_none() && seats.sitting().is_empty());
    }

    #[test]
    fn a_seated_players_keys_reach_the_seat() {
        let mut seats = Seats::new();
        // Nothing sent yet: no block. A request that is none writes none.
        assert!(seats.block(7).is_none());
        assert!(!seats.input(7, 47, &[0; 56]) && seats.block(7).is_none());
        // W held, looking a quarter turn aside.
        let w: Vec<u8> = [button::UP.to_le_bytes(), [0; 8]].concat();
        assert!(seats.input(7, SET_INPUT_BUTTONS, &w));
        let look: Vec<u8> = [0.0f32, 0.0, std::f32::consts::FRAC_PI_2, 0.0].iter().flat_map(|v| v.to_le_bytes()).collect();
        assert!(seats.input(7, SET_INPUT_MOVE, &look));
        let place = SeatPlace { vehicle: 1, body: 0, voxel: [0, 0, 0] };
        seats.attach(7, place, 3);
        // What the tick does for each that sits.
        let mut fed = [SeatInput::default(); 4];
        for sitting in seats.sitting() {
            feed(seats.block(sitting.character).unwrap(), false, &mut fed[sitting.seat as usize]);
        }
        assert_eq!((fed[3].axis_input[1], fed[0].axis_input[1]), (1.0, 0.0));
        // Sitting down turned the look ahead; the keys are still held.
        assert_eq!((fed[3].look, seats.block(7).unwrap().buttons[0]), ([0.0, -0.0], button::UP));
        // Another player's keys are another block.
        assert!(seats.input(8, SET_INPUT_BUTTONS, &[0; 16]));
        assert_eq!(seats.block(7).unwrap().buttons[0], button::UP);
    }
}
