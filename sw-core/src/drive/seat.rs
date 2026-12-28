//! The seat (class 1): from what a seated player holds down to the numbers
//! and switches the seat gives the vehicle's logic.
//!
//! Two steps, both every tick (`drive_chain.md`, 1; `logic_buttons.md`, 6):
//!
//! * [`feed`]: the character's tick copies its player's *input block* into
//!   the seat it sits in (`sub_1403F2780`): keys become axes of -1, 0 or 1,
//!   hotkeys and the trigger become switches. No request of a client is
//!   about a seat: a client only ever says which keys are down.
//! * [`tick`]: the seat's own tick (`sub_14025A680`) moves each axis toward
//!   its input - slowly for keys, at once for a stick - and sets its
//!   outputs, which the links of the logic then carry to motors, wheels
//!   and rudders.

use std::f32::consts::PI;

use crate::chip::Composite;

/// Bits of the first button word of the input block (`drive_chain.md`,
/// 1.1; the client's `sub_1407593F0` sets them, `sub_1403F2780` reads
/// them).
pub mod button {
    /// `action_left` (A): axis 1 down.
    pub const LEFT: u64 = 1 << 0;
    /// `action_right` (D): axis 1 up.
    pub const RIGHT: u64 = 1 << 1;
    /// `action_up` (W): axis 2 up.
    pub const UP: u64 = 1 << 2;
    /// `action_down` (S): axis 2 down.
    pub const DOWN: u64 = 1 << 3;
    /// `action_trim`: while held, the four key pairs move the trims.
    pub const TRIM: u64 = 1 << 6;
    /// `action_trigger`.
    pub const TRIGGER: u64 = 1 << 10;
    /// `action_pedal_left` / `_right`: axis 3 down / up.
    pub const PEDAL_LEFT: u64 = 1 << 11;
    pub const PEDAL_RIGHT: u64 = 1 << 12;
    /// `action_throttle_up` / `_down`: axis 4 up / down.
    pub const THROTTLE_UP: u64 = 1 << 13;
    pub const THROTTLE_DOWN: u64 = 1 << 14;
    /// `action_hotkey_1` is this bit, the 47 others follow.
    pub const HOTKEY_SHIFT: u32 = 15;
}

/// How many hotkeys a seat has.
pub const HOTKEYS: usize = 48;
const HOTKEY_MASK: u64 = (1 << HOTKEYS) - 1;

/// What a player holds down: the input block of its character
/// (`entity+0x2320`, 69 bytes in the original; `c2s_requests.md`, 3.1).
/// Requests 1, 100, 101 and 102 write it.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct InputBlock {
    /// Button bits; the seat reads only the first word.
    pub buttons: [u64; 2],
    /// `action_axis_1..8`: what a stick or wheel gives, as it comes.
    pub axes: [f32; 8],
    /// The stick a character is walked with.
    pub stick: [f32; 2],
    /// Where the character looks: two angles in radians.
    pub look: [f32; 2],
    /// "Analog input active" (`block+64`): set by a client that is played
    /// with a controller. Travels only in request 1.
    pub analog: bool,
}

/// What the character's tick writes into its seat (`seat+5440`,
/// `seat+5480..`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SeatInput {
    /// Where each axis is asked to be, -1 to 1 (`axis_input`).
    pub axis_input: [f32; 8],
    /// Take the axis inputs as they are, without easing toward them.
    pub direct: bool,
    /// `trim0..3`: added to the first four outputs.
    pub trim: [f32; 4],
    /// Where the occupant looks, in half turns: x, y.
    pub look: [f32; 2],
    pub trigger_in: bool,
    /// The hotkeys held, hotkey 1 in bit 0 (`key_in[0..47]`).
    pub key_in: u64,
}

impl SeatInput {
    /// Everything held is let go and the look is straight ahead, the trims
    /// stay (v1.15.33 `sub_140446F30`; `analog` is `block+64`).
    pub fn let_go(&mut self, analog: bool) {
        *self = SeatInput { trim: self.trim, direct: analog, ..SeatInput::default() };
    }
}

/// A trim's step in a tick of trim mode: both keys bring it back toward 0
/// by at most 0.05, one key moves it by 0.005.
fn trim_step(down: bool, up: bool, trim: f32) -> f32 {
    match (down, up) {
        (true, true) => -trim.signum() * trim.abs().min(0.05),
        (true, false) => -0.005,
        (false, true) => 0.005,
        (false, false) => 0.0,
    }
}

/// An angle brought into -pi .. pi.
fn wrapped(angle: f32) -> f32 {
    (angle + PI).rem_euclid(2.0 * PI) - PI
}

/// The character's tick for the seat it sits in (`sub_1403F2780`): the
/// input block becomes the seat's inputs. To be called every tick for
/// every seated player, before the vehicle's tick, when the seat's
/// definition gives its first axis or its first hotkey a node
/// ([`SeatParams::takes_input`]; `sub_1403F1D10`).
///
/// `remote` is for the seat in a character's handheld remote control
/// (`entity+0x2880 == entity`, v1.15.33 `+10496`): the look is then not
/// passed on.
pub fn feed(block: &InputBlock, remote: bool, seat: &mut SeatInput) {
    let b = block.buttons[0];
    let held = |bit: u64| b & bit != 0;
    let pair = |down: u64, up: u64| -> f32 { (if held(down) { -1.0 } else { 0.0 }) + (if held(up) { 1.0 } else { 0.0 }) };
    if !held(button::TRIM) {
        let mut wanted: [f32; 8] = [
            pair(button::LEFT, button::RIGHT),
            pair(button::DOWN, button::UP),
            pair(button::PEDAL_LEFT, button::PEDAL_RIGHT),
            pair(button::THROTTLE_DOWN, button::THROTTLE_UP),
            0.0,
            0.0,
            0.0,
            0.0,
        ];
        if block.analog {
            // Of key and stick, the one further from the middle counts.
            for (wanted, stick) in wanted.iter_mut().zip(block.axes) {
                if stick.abs() > wanted.abs() {
                    *wanted = stick;
                }
            }
        }
        seat.axis_input = wanted.map(|v: f32| v.clamp(-1.0, 1.0));
        seat.direct = block.analog;
    } else {
        // Trim mode: the axes stay as they were.
        let keys = [
            (button::LEFT, button::RIGHT),
            (button::DOWN, button::UP),
            (button::PEDAL_LEFT, button::PEDAL_RIGHT),
            (button::THROTTLE_DOWN, button::THROTTLE_UP),
        ];
        for (trim, (down, up)) in seat.trim.iter_mut().zip(keys) {
            *trim = (*trim + trim_step(held(down), held(up), *trim)).clamp(-1.0, 1.0);
        }
    }
    if !remote {
        seat.look = [wrapped(block.look[0]) / PI * 0.5, -wrapped(block.look[1]) / PI * 0.5];
    }
    seat.trigger_in = held(button::TRIGGER);
    seat.key_in = (b >> button::HOTKEY_SHIFT) & HOTKEY_MASK;
}

/// What the builder of a vehicle set on a seat, and what its definition
/// gives it (attributes of the seat in the vehicle's document, read by
/// `sub_14025BC50`; `drive_chain.md`, 1.4).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SeatParams {
    /// `axis_sensitivity`, for the first four axes; the others have 0.1.
    pub sensitivity: [f32; 4],
    /// `control_mode_<i>` is 1: the axis keeps adding its input up and
    /// stays where it is when the key is let go; one bit an axis.
    pub integrating: u8,
    /// `hotkey_<j>` is 1 (push: on while held); one bit a hotkey. A hotkey
    /// in neither this nor [`SeatParams::hotkey_toggle`] does nothing.
    pub hotkey_push: u64,
    /// `hotkey_<j>` is 0 (toggle: each press turns it over).
    pub hotkey_toggle: u64,
    /// `trigger`: 0 toggle, 1 push.
    pub trigger_mode: u32,
    /// Which hotkey outputs have a node in the seat's definition.
    pub hotkey_nodes: u64,
    /// Whether the definition has a node for the first axis, the trigger
    /// and "occupied".
    pub axis_node: bool,
    pub trigger_node: bool,
    pub seated_node: bool,
}

impl Default for SeatParams {
    /// A seat with every node, as its builder finds it: sensitivity 0.1,
    /// every hotkey and the trigger a toggle.
    fn default() -> SeatParams {
        SeatParams {
            sensitivity: [0.1; 4],
            integrating: 0,
            hotkey_push: 0,
            hotkey_toggle: HOTKEY_MASK,
            trigger_mode: 0,
            hotkey_nodes: HOTKEY_MASK,
            axis_node: true,
            trigger_node: true,
            seated_node: true,
        }
    }
}

impl SeatParams {
    /// A seat as its definition makes it, before a builder sets anything:
    /// the nodes of its on/off outputs are "occupied", the trigger and the
    /// hotkeys, those of its numbers the two looks and the axes.
    pub fn of(definition: &crate::definition::ComponentDefinition) -> SeatParams {
        let count = |kind| definition.nodes.iter().filter(|n| n.is_output && n.kind == kind).count();
        let (switches, numbers) = (count(0), count(1));
        SeatParams {
            hotkey_nodes: (1u64 << switches.saturating_sub(2).min(HOTKEYS)) - 1,
            axis_node: numbers > 2,
            trigger_node: switches > 1,
            seated_node: switches > 0,
            ..SeatParams::default()
        }
    }

    /// Whether a character's tick feeds this seat (`sub_1403F1D10`): only
    /// one whose "Axis 1" or "Hotkey 1" has a node. The passenger seats
    /// have neither.
    pub fn takes_input(&self) -> bool {
        self.axis_node || self.hotkey_nodes & 1 != 0
    }
}

/// A seat as it is: what was fed into it, and what it gives.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SeatState {
    pub input: SeatInput,
    /// Each axis, eased (`value`, `seat+5448`).
    pub value: [f32; 8],
    /// `output_0..7`: "Axis 1" (A/D), "Axis 2" (W/S), "Axis 3" (pedals),
    /// "Axis 4" (throttle keys), and four more that only a stick moves.
    pub output: [f32; 8],
    /// `hotkey_0..47`, hotkey 1 in bit 0.
    pub hotkeys: u64,
    /// `output_trigger`, `output_seated`.
    pub trigger: bool,
    pub seated: bool,
    /// `look_0`, `look_1`.
    pub look: [f32; 2],
    key_prev: u64,
    trigger_prev: bool,
}

impl SeatState {
    /// The switches of the seat's composite output: hotkeys 1 to 30, the
    /// trigger in bit 30, "occupied" in bit 31. Its numbers are the eight
    /// outputs and the two looks.
    pub fn composite(&self) -> u32 {
        (self.hotkeys & 0x3FFF_FFFF) as u32 | u32::from(self.trigger) << 30 | u32::from(self.seated) << 31
    }

    /// Its composite output: the switches, the eight outputs, the looks.
    pub fn data(&self) -> Composite {
        let mut data = Composite { bools: self.composite(), ..Composite::default() };
        data.numbers[..8].copy_from_slice(&self.output);
        data.numbers[8..10].copy_from_slice(&self.look);
        data
    }

    /// The occupant gets up (`sub_14044A400`): nothing is held any more.
    /// The eased axes are left as they are - one that is not integrating
    /// then falls back by itself - and so are toggled switches.
    pub fn leave(&mut self) {
        self.input.axis_input = [0.0; 8];
        self.input.trigger_in = false;
        self.input.key_in = 0;
    }
}

/// The output's bound (0x14025A729): `x > -1 ? (x < 1 ? x : 1) : -1`, so
/// that what is no number goes out as -1.
fn output_bound(x: f32) -> f32 {
    if x > -1.0 {
        if 1.0 > x { x } else { 1.0 }
    } else {
        -1.0
    }
}

/// The seat's tick (`sub_14025A680`; step B, from vt+856 `sub_140259FE0`,
/// which runs it only for a seat that is not damaged). `occupied` is
/// whether somebody sits in it. Read again [D] 0x14025A680: easing,
/// trigger (`def+4408` 0 toggle, 1 push, others nothing), hotkeys (only
/// those whose node is bound; composite bits for the first 30), the look
/// zeroed with nobody in the seat (0x14025AA80) and "occupied" kept as it
/// was when its node is not bound (0x14025AAEB).
pub fn tick(p: &SeatParams, seat: &mut SeatState, occupied: bool) {
    let input = seat.input;
    for i in 0..8 {
        let s = if i < 4 { p.sensitivity[i] } else { 0.1 };
        let target = input.axis_input[i];
        let value = if p.integrating & (1 << i) != 0 {
            seat.value[i] + s * s * target
        } else if input.direct {
            target
        } else {
            // `(t - v) * (s * s)` (0x14025A6FC..0x14025A70A): the square
            // first, as the original rounds it.
            seat.value[i] + (target - seat.value[i]) * (s * s)
        };
        // `maxss` then `minss` (0x14025A712): no number becomes -1.
        seat.value[i] = crate::drive::bounded(value, -1.0, 1.0);
        seat.output[i] = output_bound(seat.value[i] + if i < 4 { input.trim[i] } else { 0.0 });
    }
    if p.trigger_node {
        if p.trigger_mode == 1 {
            seat.trigger = input.trigger_in;
        } else if p.trigger_mode == 0 && input.trigger_in && !seat.trigger_prev {
            seat.trigger = !seat.trigger;
        }
    }
    seat.trigger_prev = input.trigger_in;
    // Push: as the key. Toggle: turned over when the key goes down.
    let push = p.hotkey_push & p.hotkey_nodes;
    let toggle = p.hotkey_toggle & !p.hotkey_push & p.hotkey_nodes;
    seat.hotkeys = (seat.hotkeys & !push) | (input.key_in & push);
    seat.hotkeys ^= input.key_in & !seat.key_prev & toggle;
    seat.key_prev = input.key_in;
    // The original zeroes the look when `seat+328` (the character in it)
    // is null (0x14025AA7B) and sets "occupied" when `seat+328` or
    // `seat+336` is set (0x14025AAC9..0x14025AAE3). `seat+336` is a second
    // occupant the attach function `sub_140449740` also refuses a seat for
    // (0x14044978B); nothing on this server sets it (its writer was not
    // found [?]), so with it null both tests are `occupied` here.
    if !occupied {
        seat.input.look = [0.0; 2];
    }
    seat.look = seat.input.look;
    if p.seated_node {
        seat.seated = occupied;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fed(buttons: u64, analog: Option<[f32; 8]>) -> SeatInput {
        let mut seat = SeatInput::default();
        let block = InputBlock { buttons: [buttons, 0], axes: analog.unwrap_or_default(), analog: analog.is_some(), ..InputBlock::default() };
        feed(&block, false, &mut seat);
        seat
    }

    #[test]
    fn keys_become_axes() {
        // W: axis 2 up. S: down. Both: nothing.
        assert_eq!(fed(button::UP, None).axis_input, [0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        assert_eq!(fed(button::DOWN, None).axis_input[1], -1.0);
        assert_eq!(fed(button::UP | button::DOWN, None).axis_input[1], 0.0);
        // A and D: axis 1 down and up.
        assert_eq!(fed(button::LEFT, None).axis_input[0], -1.0);
        assert_eq!(fed(button::RIGHT, None).axis_input[0], 1.0);
        // Pedals and throttle keys: axes 3 and 4.
        let seat = fed(button::PEDAL_RIGHT | button::THROTTLE_DOWN, None);
        assert_eq!((seat.axis_input[2], seat.axis_input[3], seat.direct), (1.0, -1.0, false));
        assert_eq!(fed(button::PEDAL_LEFT | button::THROTTLE_UP, None).axis_input[2..4], [-1.0, 1.0]);
        // The sticks count only with the analog flag, and then the one
        // further from the middle wins; all of it within -1 and 1.
        let sticks = [0.5, -0.25, 0.0, 3.0, -0.75, 0.0, 0.0, 9.0];
        let seat = fed(button::RIGHT | button::UP, Some(sticks));
        assert_eq!(seat.axis_input, [1.0, 1.0, 0.0, 1.0, -0.75, 0.0, 0.0, 1.0]);
        assert!(seat.direct);
        let mut seat = SeatInput::default();
        feed(&InputBlock { axes: sticks, ..InputBlock::default() }, false, &mut seat);
        assert_eq!((seat.axis_input, seat.direct), ([0.0; 8], false));
    }

    #[test]
    fn hotkeys_trigger_and_look_are_passed_on() {
        let hotkey = |n: u32| 1u64 << (button::HOTKEY_SHIFT + n - 1);
        let seat = fed(hotkey(1) | hotkey(6) | hotkey(48) | button::TRIGGER, None);
        assert_eq!((seat.key_in, seat.trigger_in), (1 | 1 << 5 | 1 << 47, true));
        // Bit 63 is hotkey 49, which no seat has; the second word is not
        // looked at.
        let mut seat = SeatInput::default();
        feed(&InputBlock { buttons: [1 << 63, u64::MAX], ..InputBlock::default() }, false, &mut seat);
        assert_eq!((seat.key_in, seat.trigger_in), (0, false));
        // The look, in half turns, y the other way up; angles of more than
        // a half turn come round.
        let block = InputBlock { look: [PI / 2.0, PI / 4.0], ..InputBlock::default() };
        feed(&block, false, &mut seat);
        assert!((seat.look[0] - 0.25).abs() < 1e-6 && (seat.look[1] + 0.125).abs() < 1e-6, "{:?}", seat.look);
        feed(&InputBlock { look: [2.5 * PI, 0.0], ..InputBlock::default() }, false, &mut seat);
        assert!((seat.look[0] - 0.25).abs() < 1e-5, "{:?}", seat.look);
        // With the remote control in hand the seat's look stays.
        feed(&InputBlock { look: [1.0, 1.0], ..InputBlock::default() }, true, &mut seat);
        assert!((seat.look[0] - 0.25).abs() < 1e-5 && seat.look[1].abs() < 1e-6, "{:?}", seat.look);
    }

    #[test]
    fn the_trim_key_turns_the_keys_into_trims() {
        let mut seat = fed(button::UP, None);
        // Trim held, D held: trim 0 goes up by 0.005 a tick, the axes
        // stay as they were.
        let block = InputBlock { buttons: [button::TRIM | button::RIGHT, 0], ..InputBlock::default() };
        for _ in 0..10 {
            feed(&block, false, &mut seat);
        }
        assert!((seat.trim[0] - 0.05).abs() < 1e-6, "{:?}", seat.trim);
        assert_eq!(seat.axis_input[1], 1.0);
        // S and the throttle-down key: trims 1 and 3 go down.
        let block = InputBlock { buttons: [button::TRIM | button::DOWN | button::THROTTLE_DOWN, 0], ..InputBlock::default() };
        feed(&block, false, &mut seat);
        assert!((seat.trim[1] + 0.005).abs() < 1e-7 && (seat.trim[3] + 0.005).abs() < 1e-7, "{:?}", seat.trim);
        // Both keys of a pair: back toward the middle, 0.05 at most.
        seat.trim[0] = 0.12;
        let block = InputBlock { buttons: [button::TRIM | button::LEFT | button::RIGHT, 0], ..InputBlock::default() };
        feed(&block, false, &mut seat);
        assert!((seat.trim[0] - 0.07).abs() < 1e-6);
        feed(&block, false, &mut seat);
        feed(&block, false, &mut seat);
        assert_eq!(seat.trim[0], 0.0);
        // A trim stops at 1.
        seat.trim[2] = 0.999;
        let block = InputBlock { buttons: [button::TRIM | button::PEDAL_RIGHT, 0], ..InputBlock::default() };
        feed(&block, false, &mut seat);
        assert_eq!(seat.trim[2], 1.0);
    }

    #[test]
    fn a_key_moves_its_axis_a_hundredth_of_the_way_each_tick() {
        let p = SeatParams::default();
        let mut seat = SeatState { input: fed(button::UP, None), ..SeatState::default() };
        tick(&p, &mut seat, true);
        assert!((seat.output[1] - 0.01).abs() < 1e-7 && seat.seated);
        for _ in 1..100 {
            tick(&p, &mut seat, true);
        }
        // 1 - 0.99 ^ 100.
        assert!((seat.output[1] - 0.6340).abs() < 1e-3, "{}", seat.output[1]);
        // Let go, it falls back the same way.
        seat.leave();
        tick(&p, &mut seat, false);
        assert!((seat.output[1] - 0.6340 * 0.99).abs() < 1e-3 && !seat.seated);
        // A stick is followed at once.
        let mut seat = SeatState { input: fed(0, Some([0.0, -0.4, 0.0, 0.0, 0.0, 0.7, 0.0, 0.0])), ..SeatState::default() };
        tick(&p, &mut seat, true);
        assert_eq!((seat.output[1], seat.output[5]), (-0.4, 0.7));
        // A higher sensitivity is quicker: 0.5 squared a tick.
        let quick = SeatParams { sensitivity: [0.5; 4], ..p };
        let mut seat = SeatState { input: fed(button::LEFT, None), ..SeatState::default() };
        tick(&quick, &mut seat, true);
        assert_eq!(seat.output[0], -0.25);
    }

    #[test]
    fn an_integrating_axis_stays_where_it_was_put() {
        // The tractor's seat: control_mode_3 = 1.
        let p = SeatParams { integrating: 1 << 3, ..SeatParams::default() };
        let mut seat = SeatState { input: fed(button::THROTTLE_UP, None), ..SeatState::default() };
        for _ in 0..30 {
            tick(&p, &mut seat, true);
        }
        assert!((seat.output[3] - 0.3).abs() < 1e-5, "{}", seat.output[3]);
        seat.input = fed(0, None);
        tick(&p, &mut seat, true);
        assert!((seat.output[3] - 0.3).abs() < 1e-5);
        // It stops at 1, and the trim is added to what goes out.
        seat.input = fed(button::THROTTLE_UP, None);
        seat.input.trim[3] = -0.5;
        for _ in 0..200 {
            tick(&p, &mut seat, true);
        }
        assert_eq!((seat.value[3], seat.output[3]), (1.0, 0.5));
    }

    #[test]
    fn hotkeys_toggle_or_follow_their_keys() {
        // The tractor's seat: hotkeys 1, 3, 4, 5 and 6 push, 2 a toggle.
        let push = 0b111101;
        let p = SeatParams { hotkey_push: push, hotkey_toggle: !push & HOTKEY_MASK, trigger_mode: 1, ..SeatParams::default() };
        let key = |n: u32| 1u64 << (button::HOTKEY_SHIFT + n - 1);
        let mut seat = SeatState::default();
        let step = |seat: &mut SeatState, buttons: u64| {
            feed(&InputBlock { buttons: [buttons, 0], ..InputBlock::default() }, false, &mut seat.input);
            tick(&p, seat, true);
            (seat.hotkeys, seat.trigger)
        };
        // Held: hotkey 1 is on while held, hotkey 2 turns on once.
        assert_eq!(step(&mut seat, key(1) | key(2) | button::TRIGGER), (0b11, true));
        assert_eq!(step(&mut seat, key(1) | key(2)), (0b11, false));
        // Let go: 1 goes off, 2 stays.
        assert_eq!(step(&mut seat, 0), (0b10, false));
        // Pressed again: 2 goes off.
        assert_eq!(step(&mut seat, key(2)), (0, false));
        assert_eq!(step(&mut seat, key(48)), (1 << 47, false));
        assert_eq!(seat.composite(), 1 << 31);
        // A trigger that toggles.
        let p = SeatParams::default();
        let mut seat = SeatState::default();
        for (held, on) in [(true, true), (true, true), (false, true), (true, false)] {
            seat.input.trigger_in = held;
            tick(&p, &mut seat, false);
            assert_eq!(seat.trigger, on);
        }
        // A hotkey without a node in the definition does nothing, and a
        // seat with neither axis nor first hotkey is not fed at all.
        let bare = SeatParams { hotkey_nodes: 0, axis_node: false, ..SeatParams::default() };
        let mut seat = SeatState::default();
        seat.input.key_in = 0b11;
        tick(&bare, &mut seat, true);
        assert_eq!(seat.hotkeys, 0);
        assert!(!bare.takes_input() && SeatParams::default().takes_input());
        assert!(SeatParams { axis_node: false, ..SeatParams::default() }.takes_input());
    }

    /// `sub_14025A680` bounds with `maxss`/`minss` and then `comiss`: an
    /// axis that is no number - a sensitivity of NaN in the document, or
    /// what a stick sent - holds and gives -1, not NaN.
    #[test]
    fn an_axis_that_is_no_number_gives_minus_one() {
        let p = SeatParams { sensitivity: [f32::NAN, 0.1, 0.1, 0.1], ..SeatParams::default() };
        let mut seat = SeatState { input: fed(button::RIGHT, None), ..SeatState::default() };
        tick(&p, &mut seat, true);
        assert_eq!((seat.value[0], seat.output[0]), (-1.0, -1.0));
        let mut seat = SeatState::default();
        seat.input.direct = true;
        seat.input.axis_input[5] = f32::NAN;
        tick(&SeatParams::default(), &mut seat, false);
        assert_eq!((seat.value[5], seat.output[5], seat.look), (-1.0, -1.0, [0.0; 2]));
    }
}
