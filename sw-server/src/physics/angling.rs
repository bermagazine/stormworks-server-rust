//! The line of a fishing rod in a character's hand: a rope of type 6
//! (`super::ropes`, `sub_140483230`, `sub_14047C830`) from the rod's tip
//! to the hook, with the float held to one of its nodes on the way, paid
//! out and reeled in by the character's own tick (`sub_14063F630`, the
//! branch of item 81). Addresses are those of v1.15.33.

use sw_core::fish::{Fish, SPECIES};
use sw_core::space::RopeId;

use super::{ropes, Physics, Vehicle};

/// The movables of the float (object 74) and of the hook (75), and where on
/// them the line is tied (`sub_14049A440`, 0x14063F630's `v727`, `v725`).
pub(crate) const FLOAT: u32 = 167;
pub(crate) const HOOK: u32 = 169;
const FLOAT_EYE: [f64; 3] = [0.0, -0.16, 0.0];
const HOOK_EYE: [f64; 3] = [0.0, 0.19, 0.0];

/// The metres of line below the float, by the rod's number
/// (`dword_140959B50`).
const BELOW: [f32; 5] = [5.0, 10.0, 20.0, 30.0, 40.0];
/// The shortest and the longest a line gets.
const SHORTEST: f32 = 1.0;
const LONGEST: f32 = 60.0;
/// What a line weighs, in 16 nodes.
const MASS: f32 = ropes::TYPE6_MASS;
/// The movables' `+624` while the line is not being cast.
const STILL: f32 = 0.9;

/// Where a rod's tip is in the frame of who holds it (0x1406452E0). It is
/// meant to be a place in the hand (`entity+8296`), but only the drawing
/// moves that from its owner's middle, and a dedicated server draws nothing:
/// the line hangs beside the capsule, whichever way its owner looks, and the
/// point 0x140613750 writes into its anchor each tick is always this one. The
/// clients draw their own line from their own hand.
const TIP: [f64; 3] = [-1.88, -0.01, 0.0];

/// What the character does with its line (`entity+16840`, event 180).
pub(crate) mod state {
    pub const HANGS: u32 = 0;
    pub const DRAWS_BACK: u32 = 1;
    pub const CASTS: u32 = 2;
    /// The line is out and waits.
    #[cfg(test)]
    pub const WAITS: u32 = 3;
    pub const REELS: u32 = 4;
}

fn below(rod: u32) -> f32 {
    BELOW.get(rod as usize).copied().unwrap_or(BELOW[0])
}

/// The node of the line the float is on.
fn float_node(rod: u32) -> u32 {
    let below = below(rod);
    15 - ((below / ((below + 20.0) / 15.0)) + 0.5).floor() as u32
}

#[derive(Debug, Clone)]
pub(crate) struct Line {
    character: u32,
    float: u32,
    hook: u32,
    rope: RopeId,
    reel: Reel,
}

#[derive(Debug, Clone, PartialEq)]
struct Reel {
    /// `rope+136`.
    length: f32,
    /// `entity+16896`: metres a tick it is reeled out.
    reel: f32,
    /// `+16900`: how hard the fish pulls, `+16904`: how near the line is
    /// to breaking.
    pull: f32,
    strain: f32,
}

impl Default for Reel {
    fn default() -> Reel {
        Reel { length: 1.0, reel: 0.0, pull: 0.0, strain: 0.0 }
    }
}

impl Reel {
    /// The character's tick with the line `span` metres long as it hangs
    /// (0x14063F630's end). True when the fish gets off.
    fn tick(&mut self, does: u32, rod: u32, span: f32, fish: Option<&Fish>) -> bool {
        if does == state::CASTS {
            let whole = below(rod) + 20.0;
            self.length = (((whole - self.length) * 0.01) + 0.1) + self.length;
            if self.length >= whole {
                self.length = whole;
            }
        }
        let mut reel = if does == state::REELS { -0.03 } else { 0.0 };
        let (mut pull, mut haste) = (0.0, 0.03);
        let mut off = false;
        let mut rests = true;
        if let Some(fish) = fish.filter(|f| f.swim.wet > 0.5) {
            let hard = f32::from_bits(SPECIES[fish.kind as usize % SPECIES.len()].w48);
            let flees = fish.state == sw_core::fish::swim::FLEES;
            if flees && fish.timers[0] < 30 && fish.swim.hung > (3600.0 - (hard * 1800.0)) as i32 {
                off = true;
                rests = false;
            } else if span / self.length > 1.0 && flees {
                (pull, haste) = (hard, (hard * 0.04) + 0.01);
                rests = false;
                if does == state::REELS {
                    reel = -0.005;
                    self.strain += (self.reel.abs() * self.pull) * 5.0;
                }
            }
        }
        if rests {
            self.strain += (0.0 - self.strain) * 0.05;
        }
        self.pull += (pull - self.pull) * haste;
        self.reel += (reel - self.reel) * 0.2;
        self.length = (self.reel + self.length).max(SHORTEST).min(LONGEST);
        self.strain = self.strain.max(0.0).min(1.0);
        off
    }
}

impl Physics {
    /// Where the tip of a character's rod is.
    pub(crate) fn rod_tip(&self, character: u32) -> Option<[f64; 3]> {
        let (at, turn) = self.stands_turned(character)?;
        Some([0, 1, 2].map(|k| at[k] + TIP[0] * turn[k] + TIP[1] * turn[3 + k] + TIP[2] * turn[6 + k]))
    }

    /// Whether there are ropes at all: only Bullet has them.
    pub(crate) fn ropes_hang(&self) -> bool {
        self.space.is_bullet()
    }

    /// Whether a character has a line out.
    pub(crate) fn has_line(&self, character: u32) -> bool {
        self.lines.iter().any(|l| l.character == character)
    }

    /// Ties a character's float and hook to its rod, a metre of line in
    /// all. False without one of their bodies.
    pub(crate) fn tie_line(&mut self, character: u32, float: u32, hook: u32, rod: u32) -> bool {
        let Some(hand) = self.character_standing(character) else { return false };
        let (Some(floats), Some(hooks)) = (self.movable_body(float), self.movable_body(hook)) else { return false };
        let held = [(0, hand, TIP), (float_node(rod), floats, FLOAT_EYE), (15, hooks, HOOK_EYE)];
        let Some(rope) = self.space.add_soft_line(&held, ropes::RES, f64::from(MASS), 1.0) else { return false };
        let velocity = self.character_goes(character).map(f64::from);
        for node in 0..16 {
            self.space.set_soft_rope_velocity(rope, node, velocity);
        }
        self.lines.push(Line { character, float, hook, rope, reel: Reel::default() });
        true
    }

    /// A character's line goes.
    pub(crate) fn cut_line(&mut self, character: u32) {
        if let Some(i) = self.lines.iter().position(|l| l.character == character) {
            let line = self.lines.remove(i);
            self.space.remove_soft_rope(line.rope);
        }
    }

    /// Event 180, state 2 after 1: the float and the hook fly off, at 30
    /// m/s when the rod was drawn back all the way, and the line after
    /// them.
    pub(crate) fn cast_line(&mut self, character: u32, along: [f32; 3], drawn: f32) {
        let Some((rope, tied)) = self.lines.iter().find(|l| l.character == character).map(|l| (l.rope, [l.float, l.hook])) else { return };
        let goes = self.character_goes(character);
        let up = [0.0, 0.25, 0.0];
        let velocity: [f32; 3] = std::array::from_fn(|k| goes[k] + ((along[k] + up[k]) * drawn) * 30.0);
        for body in tied.map(|id| self.movable_body(id)).into_iter().flatten() {
            self.space.npc_rouse(body);
            self.space.npc_velocity(body, velocity);
        }
        for node in 0..16u32 {
            self.space.set_soft_rope_velocity(rope, node, velocity.map(|v| f64::from(v / (node + 1) as f32)));
        }
    }

    /// The tick of a character's line; true when the fish on it gets off.
    pub(crate) fn line_tick(&mut self, vehicles: &[Vehicle], character: u32, does: u32, rod: u32, fish: Option<&Fish>) -> bool {
        let Some(i) = self.lines.iter().position(|l| l.character == character) else { return false };
        let rooms = self.rooms(vehicles);
        let line = &mut self.lines[i];
        let nodes = ropes::float_nodes(&mut self.space, line.rope, MASS, |n| rooms.water(vehicles, n));
        let span = match (nodes.first(), nodes.last()) {
            (Some(a), Some(b)) => [0, 1, 2].map(|k| (b[k] - a[k]).powi(2)).iter().sum::<f64>().sqrt() as f32,
            _ => 0.0,
        };
        let off = line.reel.tick(does, rod, span, fish);
        self.space.set_soft_rope_length(line.rope, f64::from(line.reel.length));
        for id in [line.float, line.hook] {
            if let Some(l) = self.movables.list.of_mut(id) {
                l.drag = if does == state::CASTS { 0.0 } else { STILL };
            }
        }
        off
    }

    /// The metres of line a character has out.
    #[cfg(test)]
    pub(crate) fn line_length(&self, character: u32) -> Option<f32> {
        self.lines.iter().find(|l| l.character == character).map(|l| l.reel.length)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_float_is_as_far_from_the_hook_as_the_rod_says() {
        assert_eq!([0, 1, 2, 3, 4, 9].map(float_node), [12, 10, 7, 6, 5, 12]);
    }

    #[test]
    fn a_cast_pays_the_whole_line_out_and_reeling_brings_it_back() {
        let mut l = Reel::default();
        // Each tick a hundredth of what is left and a tenth of a metre.
        l.tick(state::CASTS, 0, 1.0, None);
        assert!((l.length - 1.34).abs() < 1e-5, "{}", l.length);
        for _ in 0..200 {
            l.tick(state::CASTS, 0, 1.0, None);
        }
        assert_eq!(l.length, 25.0);
        for _ in 0..100 {
            l.tick(state::REELS, 0, 1.0, None);
        }
        assert!((l.length - (25.0 - 0.03 * 96.0)).abs() < 0.01, "{}", l.length);
        for _ in 0..1000 {
            l.tick(state::REELS, 0, 1.0, None);
        }
        assert_eq!(l.length, 1.0);
    }

    #[test]
    fn a_fish_that_fights_strains_the_line_while_it_is_reeled_and_gets_off_in_the_end() {
        let mut wildlife = sw_core::fish::Wildlife::new();
        wildlife.add(42, sw_core::fish::swim::FLEES, [0.0; 3], [0.0, 0.0, 1.0], 1.0);
        let mut fish = wildlife.fish.remove(0);
        fish.timers[0] = 100;
        let mut l = Reel::default();
        l.length = 20.0;
        for _ in 0..300 {
            assert!(!l.tick(state::REELS, 0, 25.0, Some(&fish)));
        }
        assert!(l.strain > 0.0 && l.pull > 0.0, "{l:?}");
        let strained = l.strain;
        l.tick(state::WAITS, 0, 25.0, Some(&fish));
        assert_eq!(l.strain, strained);
        l.tick(state::WAITS, 0, 10.0, Some(&fish));
        assert!(l.strain < strained);
        (fish.timers[0], fish.swim.hung) = (29, 3601);
        assert!(l.tick(state::WAITS, 0, 10.0, Some(&fish)));
    }
}
