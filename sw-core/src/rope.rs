//! Winches (class 20: `winch_*`, `winch_electric`, `water_hose`): a rope
//! between the winch on one body and its hook (the "b" half) on another,
//! reeled in and out by the winch's two on/off inputs
//! (`reference/notes/joints.md`, 2.6).
//!
//! Read in IDA for this (v1.15.26), the tick `sub_1402F65F0` (step C):
//!
//! ```text
//! up, down = the first and second on/off input ("Up", "Down"); damage: neither
//! if up:   cable -= input_velocity * 0.004 * consume(0.01)
//! if down: cable += input_velocity * 0.004 * consume(0.01)
//! d = |anchor B - anchor A| in the world ; f = clamp(d / cable_length, 0, 1)
//! cable = max(cable, f - (damage > 1 ? 0.01 : 0.1))      // a share against metres, as read
//! nodes of the rope under water get (0, 166.67, 0) N
//! cable = clamp(cable, 0.25, cable_length) ; rope rest length = cable ; output "Length" = cable
//! ```
//!
//! The rope (`sub_1402F5B50`, the winch's build): a soft body of 10 nodes
//! (`create_rope` of resolution 8, `sub_1400F66F0`), 20 kg, in a line from
//! the winch's anchor to 0.25 m out along the winch's z, its rest length
//! that 0.25; the first node held to the winch's body at its anchor, the
//! last (node 9) to the hook's body at the hook's. It only pulls: the
//! links are solved for their length, nothing pushes the ends apart. Each
//! tick a node under the sea gets [`NODE_LIFT`] upward.
//!
use crate::joint::Command;

/// The class.
pub const CLASS_WINCH: u32 = crate::joint::CLASS_WINCH;
/// Metres a tick the cable goes in or out at full `input_velocity`
/// (0.0040000002 in `sub_1402F65F0`).
pub const REEL_STEP: f32 = 0.004;
/// The shortest the cable gets (0.25, the clamp of the tick).
pub const SHORTEST: f32 = 0.25;
/// What the rule "never shorter than the hook is far" takes off the share
/// of the length the hook is away (0.1; 0.01 when the winch is damaged).
pub const SLACK: f32 = 0.1;

/// A winch as built: the anchors of its rope, in metres of the vehicle's
/// grid, and how it reels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Params {
    /// The anchor on the winch's body (`R * constraint_pos_parent +
    /// 0.25 vp`) and on its hook's (`R * constraint_pos_child +
    /// 0.25 partner.vp`, the winch's R).
    pub anchors: [[f32; 3]; 2],
    /// `cable_length`: the longest it reels out to.
    pub length: f32,
    /// `input_velocity`: how fast it reels, a share of [`REEL_STEP`].
    pub speed: f32,
    /// The winch's z turned into the vehicle's grid, times [`ROPE_START`]:
    /// where its rope's line ends when made.
    pub out: [f32; 3],
}

/// What a winch keeps: `cable_position` (its state's and its "Length"
/// output), the anchors' distance as the world last had it.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct State {
    pub cable_position: f32,
    pub reading: f64,
    /// What the world's rope was last told, in metres.
    pub command: Command,
}

/// The rope's soft body (`sub_1402F5B50`): `res` 8 (10 nodes), 20 kg.
pub const ROPE_RES: u32 = 8;
pub const ROPE_MASS: f32 = 20.0;
/// How far out along the winch's z its rope's line starts (0.25).
pub const ROPE_START: f32 = 0.25;
/// The upward force a node of the rope gets while under the sea
/// (`sub_1402F65F0`: `(0, 166.66667, 0)`, 0x4326AAAB), newtons.
pub const NODE_LIFT: f32 = 166.666_67;

/// What a press of "Up" or "Down" draws, each, a tick (0.0099999998 in
/// `sub_1402F65F0`, 0x1402F6681 / 0x1402F66C5).
pub const REEL_DRAW: f32 = 0.009_999_999_8;
/// The slack of a winch damaged beyond 1 (0.0099999998).
pub const DAMAGED_SLACK: f32 = 0.009_999_999_8;

/// The original's bound to 0..1 (`if x > 0 { if x >= 1 {1} else {x} } else
/// {0}`): no number is 0.
fn share(x: f32) -> f32 {
    if x > 0.0 {
        if x >= 1.0 { 1.0 } else { x }
    } else {
        0.0
    }
}

/// The winch's tick (`sub_1402F65F0`, step C, for a winch with a rope
/// `comp+1176`): its "Up" and "Down" inputs (`+1208`, `+1248`; neither
/// when damaged, `comp+8 != 0`), its damage, and its electricity: "Up"
/// and "Down" each draw [`REEL_DRAW`] and reel by the share they got,
/// "Up" first. The rope's length is in the command's `target`.
pub fn tick(p: &Params, s: &mut State, up: bool, down: bool, damage: u32, electricity: &mut impl crate::drive::Electricity) -> Command {
    let (up, down) = if damage == 0 { (up, down) } else { (false, false) };
    let mut cable = s.cable_position;
    if up {
        let got = electricity.consume(REEL_DRAW);
        cable -= (p.speed * REEL_STEP) * got;
    }
    if down {
        let got = electricity.consume(REEL_DRAW);
        cable += (p.speed * REEL_STEP) * got;
    }
    // The anchors' distance against the cable's length, as a share
    // (0x1402F680B..), less the slack, holds it from below.
    let far = share(s.reading as f32 / p.length);
    let slack = if damage > 1 { DAMAGED_SLACK } else { SLACK };
    cable = cable.max(far - slack);
    // `fminf(fmaxf(cable, 0.25), cable_length)` (0x1402F68F0).
    let cable = cable.max(SHORTEST).min(p.length);
    s.cable_position = cable;
    s.command = Command { on: true, strength: 0.0, target: cable };
    s.command
}

pub fn is_moving(up: bool, down: bool) -> bool {
    up != down
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_winch_reels_in_and_out_within_its_cable() {
        use crate::drive::Infinite;
        let p = Params { anchors: [[0.0; 3]; 2], length: 20.0, speed: 1.0, out: [0.0, 0.0, 0.25] };
        let mut s = State::default();
        // At first as short as it goes.
        assert_eq!(tick(&p, &mut s, false, false, 0, &mut Infinite).target, SHORTEST);
        for _ in 0..250 {
            tick(&p, &mut s, false, true, 0, &mut Infinite);
        }
        assert!((s.cable_position - 1.25).abs() < 1e-4, "{s:?}");
        for _ in 0..100 {
            tick(&p, &mut s, true, false, 0, &mut Infinite);
        }
        assert!((s.cable_position - 0.85).abs() < 1e-4, "{s:?}");
        // Unpowered, it stays.
        tick(&p, &mut s, true, false, 0, &mut crate::drive::Unpowered);
        assert!((s.cable_position - 0.85).abs() < 1e-4);
        // Never out beyond its cable.
        s.cable_position = 30.0;
        assert_eq!(tick(&p, &mut s, false, true, 0, &mut Infinite).target, 20.0);
    }

    /// `sub_1402F65F0`: each pressed input draws 0.01 and reels by the
    /// share it got; a damaged winch takes neither input, and one damaged
    /// beyond 1 holds the cable with a slack of 0.01 instead of 0.1.
    #[test]
    fn a_winch_draws_per_input_and_damage_stops_it() {
        struct Half(Vec<f32>);
        impl crate::drive::Electricity for Half {
            fn consume(&mut self, amount: f32) -> f32 {
                self.0.push(amount);
                0.5
            }
        }
        let p = Params { anchors: [[0.0; 3]; 2], length: 20.0, speed: 2.0, out: [0.0, 0.0, 0.25] };
        let mut s = State { cable_position: 5.0, ..State::default() };
        let mut e = Half(Vec::new());
        tick(&p, &mut s, false, true, 0, &mut e);
        assert_eq!(e.0, vec![REEL_DRAW]);
        assert_eq!(s.cable_position, 5.0 + 2.0 * REEL_STEP * 0.5);
        e.0.clear();
        tick(&p, &mut s, true, true, 0, &mut e);
        assert_eq!(e.0, vec![REEL_DRAW, REEL_DRAW]);
        e.0.clear();
        let before = s.cable_position;
        tick(&p, &mut s, true, true, 1, &mut e);
        assert!(e.0.is_empty());
        assert_eq!(s.cable_position, before);
        // The hook 19.9 m away of 20: a share of 0.995 less the slack.
        s.cable_position = 0.5;
        s.reading = 19.9;
        tick(&p, &mut s, false, false, 0, &mut e);
        assert_eq!(s.cable_position, (19.9f32 / 20.0 - SLACK).max(0.5));
        s.cable_position = 0.25;
        tick(&p, &mut s, false, false, 2, &mut e);
        assert_eq!(s.cable_position, 19.9f32 / 20.0 - DAMAGED_SLACK);
    }
}
