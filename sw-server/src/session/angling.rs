//! Fishing rods in hands (item 81, `sub_14063F630`), on the host: a rod
//! held up lets a line down with a float (object 74) and a hook (75) on
//! it, told to every peer with event 178
//! `assign_fishing_movable_objects_to_character`; one put away takes them
//! back in. The angler's client says what is done with the line (request
//! 108, event 180 `set_fishing_state`); the line itself is
//! `physics::angling`'s. Addresses are those of v1.15.33.

use super::*;
use crate::physics::angling::state;
use sw_proto::object::Item;

const ROD: u32 = 81;
/// The float and the hook, and how far above the rod's tip the float is
/// made (`sub_1406452E0`).
const FLOAT: u32 = 74;
const HOOK: u32 = 75;
const FLOAT_ABOVE: f64 = 0.5;
/// How far up the arms are for the line to come down (`v615`).
const RAISED: f32 = 0.75;
/// How an entity moves when it swims (`+1128`), and the state in which it
/// is in the water (`+1132`).
const SWIMMING: u32 = 3;
const IN_WATER: u32 = 6;

/// A `c_math_blend_value<float>`: `to` +16, `now` +20, `tick` +24, `ticks`
/// +28, `from` +32, `by` +36.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Blend {
    to: f32,
    now: f32,
    tick: f32,
    ticks: f32,
    from: f32,
    by: f32,
    /// Slow at both ends (`sub_140797160`, 3 / 0 with a power of 2);
    /// otherwise even.
    eased: bool,
}

impl Blend {
    fn new(ticks: f32, eased: bool) -> Blend {
        Blend { to: 0.0, now: 0.0, tick: 0.0, ticks, from: 0.0, by: 0.0, eased }
    }

    /// `sub_1407421E0`.
    fn go(&mut self, to: f32) {
        if to != self.to {
            if (to - self.to).abs() > 0.1 {
                self.tick = 0.0;
            }
            self.to = to;
            self.from = self.now;
            self.by = to - self.now;
        }
    }

    fn step(&mut self) {
        if self.by.abs() <= 0.001 || self.ticks < self.tick {
            (self.now, self.from, self.by, self.tick) = (self.to, self.to, 0.0, 0.0);
            return;
        }
        if self.tick != 0.0 {
            self.now = if self.eased { self.ease() } else { (self.tick * self.by) / self.ticks + self.from };
        }
        self.tick += 1.0;
    }

    fn ease(&self) -> f32 {
        let half = self.by * 0.5;
        let t = self.tick / (self.ticks * 0.5).max(1.0);
        if t >= 1.0 {
            self.from - ((((t - 1.0) - 2.0) * (t - 1.0)) - 1.0) * half
        } else {
            ((t * half) * t) + self.from
        }
    }
}

/// What the host knows of a character with something in its hand.
#[derive(Debug, Clone)]
pub(super) struct Angler {
    character: u32,
    /// `+17768`: how far up it holds what it holds.
    arms: Blend,
    /// `+16848`: how far the rod is drawn back.
    drawn: Blend,
    /// `+16840`.
    does: u32,
    /// `+16844`.
    line: bool,
    pub(super) float: Option<u32>,
    pub(super) hook: Option<u32>,
}

impl Angler {
    fn new(character: u32) -> Angler {
        Angler { character, arms: Blend::new(16.0, false), drawn: Blend::new(60.0, true), does: state::HANGS, line: false, float: None, hook: None }
    }
}

/// Event 178.
fn assigned(float: Option<u32>, hook: Option<u32>, character: u32) -> PoolItem {
    let mut body = Vec::with_capacity(12);
    for v in [float.unwrap_or(u32::MAX), hook.unwrap_or(u32::MAX), character] {
        body.extend(v.to_le_bytes());
    }
    PoolItem { type_id: 178, body }
}

/// What a character has in its hand (`object+576`, `+588`).
fn in_hand(object: &Object) -> Option<&Item> {
    let Body::Character { character, .. } = &object.body else { return None };
    let k = usize::try_from(character.inventory.active_item_index).ok()?.checked_sub(1)?;
    character.inventory.items.get(k)
}

impl Sessions {
    /// The rods' part of the characters' equipment tick. Nothing is kept
    /// of a character with empty hands and no line out.
    pub(super) fn angling_tick(&mut self) {
        let players = self.peers.iter().filter(|p| p.state == PeerState::Loaded).filter_map(|p| p.character.as_ref());
        let held: Vec<(u32, Item)> = players
            .chain(self.loose.iter())
            .filter_map(|c| in_hand(c).filter(|i| i.item != 0).map(|i| (c.id as u32, *i)))
            .collect();
        // Tackle no rod holds: a saved game's (`sub_14049BFF0`).
        let ours = |id: i32| self.anglers.iter().any(|a| [a.float, a.hook].contains(&Some(id as u32)));
        let lost: Vec<u32> = self.loose.iter().filter(|o| matches!(o.body, Body::Other(FLOAT | HOOK)) && !ours(o.id)).map(|o| o.id as u32).collect();
        for id in lost {
            self.discard_tackle(id);
        }
        for (id, _) in &held {
            if !self.anglers.iter().any(|a| a.character == *id) {
                self.anglers.push(Angler::new(*id));
            }
        }
        let mut anglers = std::mem::take(&mut self.anglers);
        anglers.retain_mut(|a| {
            let item = held.iter().find(|(id, _)| *id == a.character).map(|(_, i)| i);
            self.angler_tick(a, item);
            item.is_some() || a.line || a.arms.now != 0.0
        });
        self.anglers = anglers;
    }

    fn angler_tick(&mut self, a: &mut Angler, item: Option<&Item>) {
        let id = a.character;
        let Some(physics) = self.physics.as_ref() else { return };
        // Whoever carries, is carried or swims has its hands full
        // (0x140613750, `+652`, `+1128`, `+1132`). UNVERIFIED: that a held
        // item of the kinds 22, 16 and 7 is only up while it is in use, and
        // the classes of items that are up in the water too, are left out.
        let lowered = physics.carrying(id).is_some()
            || physics.carrier_of(id).is_some()
            || physics.moves_as(id).is_none_or(|(moving, state)| moving == SWIMMING || (state == IN_WATER && moving != 0));
        let up = item.is_some_and(|i| !i.is_surpressed) && !lowered;
        a.arms.go(if up { 1.0 } else { 0.0 });
        a.arms.step();
        let rod = item.filter(|i| i.item == ROD && !i.is_surpressed && a.arms.now >= RAISED);
        a.line = rod.is_some();
        let Some(rod) = rod.map(|i| i.uses) else {
            a.does = state::HANGS;
            self.take_line_in(a);
            return;
        };
        if a.float.is_none() && a.hook.is_none() {
            self.let_line_down(a);
        }
        a.drawn.ticks = if a.does == state::DRAWS_BACK { 60.0 } else { 8.0 };
        a.drawn.go(if a.does == state::DRAWS_BACK { 1.0 } else { 0.0 });
        a.drawn.step();
        let (Some(float), Some(hook)) = (a.float, a.hook) else { return };
        let fish = self.wildlife.fish.iter().find(|f| f.swim.hook.is_some_and(|h| h.hook == hook));
        let fish_id = fish.map(|f| f.id);
        let Some(physics) = self.physics.as_mut() else { return };
        if !physics.has_line(id) && !physics.tie_line(id, float, hook, rod) {
            return;
        }
        let vehicles = self.world.as_ref().map_or(&[][..], |w| w.spawned());
        if physics.line_tick(vehicles, id, a.does, rod, fish) {
            // The host asks for it as every peer does (request 110): the
            // fish tears itself off.
            let mut body = Vec::with_capacity(84);
            for v in [id, float, hook, fish_id.unwrap_or(0), 3] {
                body.extend(v.to_le_bytes());
            }
            body.resize(84, 0);
            self.hook_fish(&body);
            self.tell_everyone_item(&PoolItem { type_id: 179, body });
        }
    }

    /// `sub_1406452E0`: the float and the hook are made at the rod's tip,
    /// as fast as the character, told to everyone and to the addons
    /// (`onObjectLoad`), then whose they are.
    fn let_line_down(&mut self, a: &mut Angler) {
        let Some(physics) = self.physics.as_ref().filter(|p| p.ropes_hang()) else { return };
        let Some(tip) = physics.rod_tip(a.character) else { return };
        let velocity = physics.character_goes(a.character);
        let Some(world) = self.world.as_mut() else { return };
        let ids = [world.new_object_id(), world.new_object_id()];
        for (id, kind, above) in [(ids[0], FLOAT, FLOAT_ABOVE), (ids[1], HOOK, 0.0)] {
            let mut transform = [0.0; 16];
            (transform[0], transform[5], transform[10], transform[15]) = (1.0, 1.0, 1.0, 1.0);
            transform[12..15].copy_from_slice(&[tip[0], tip[1] + above, tip[2]]);
            let mut object = Object::new(id as i32, Body::Other(kind), transform);
            object.movable_velocity = velocity;
            self.finish_object_load(object);
        }
        if let Some(physics) = self.physics.as_mut() {
            physics.keep_movables(&self.loose);
        }
        self.give_line(a, Some(ids[0] as u32), Some(ids[1] as u32));
    }

    /// The rod is put away: its float and its hook go, and the line.
    fn take_line_in(&mut self, a: &mut Angler) {
        if a.float.is_none() && a.hook.is_none() {
            return;
        }
        for id in [a.float, a.hook].into_iter().flatten() {
            self.discard_tackle(id);
        }
        if let Some(physics) = self.physics.as_mut() {
            physics.cut_line(a.character);
        }
        self.give_line(a, None, None);
    }

    /// A float or a hook goes for good (`object+4`, `+5`).
    fn discard_tackle(&mut self, id: u32) {
        match self.loose.iter_mut().find(|o| o.id as u32 == id) {
            Some(object) => {
                object.is_discard = true;
                self.let_object_go(id);
            }
            None => {
                self.streamer.away.take(id);
                self.object_removed(id);
            }
        }
    }

    /// Event 178, on the host's copy too (`object+1260`, `+1264`).
    fn give_line(&mut self, a: &mut Angler, float: Option<u32>, hook: Option<u32>) {
        (a.float, a.hook) = (float, hook);
        if let Some(Body::Character { character, .. }) = self.any_character(a.character).map(|o| &mut o.body) {
            character.fishing_float_movable_id = float.map_or(-1, |id| id as i32);
            character.fishing_hook_movable_id = hook.map_or(-1, |id| id as i32);
        }
        self.tell_everyone_item(&assigned(float, hook, a.character));
    }

    /// Event 180 on the host's copy (case 0xB4 of `sub_1406F8DF0`): the
    /// character, what it does with the line, and which way.
    pub(super) fn set_fishing_state(&mut self, body: &[u8]) {
        let word = |at: usize| body.get(at..at + 4).map(|b| u32::from_le_bytes(b.try_into().expect("4 bytes")));
        let (Some(id), Some(does)) = (word(0), word(4)) else { return };
        let Some(along) = [8, 12, 16].map(word).into_iter().collect::<Option<Vec<u32>>>() else { return };
        let Some(a) = self.anglers.iter_mut().find(|a| a.character == id) else { return };
        let was = std::mem::replace(&mut a.does, does);
        if was == state::DRAWS_BACK && does == state::CASTS {
            let along: [f32; 3] = std::array::from_fn(|k| f32::from_bits(along[k]));
            // Which way he looks, of length 1 in the game's own client: what
            // is far from it is no cast.
            if !along.iter().all(|v| v.abs() < 1e3) {
                return;
            }
            let drawn = a.drawn.now;
            if let Some(physics) = self.physics.as_mut() {
                physics.cast_line(id, along, drawn);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::character as ch;

    #[test]
    fn arms_come_up_even_and_a_rod_is_drawn_back_slow_at_both_ends() {
        let mut arms = Blend::new(16.0, false);
        arms.go(1.0);
        let up = (1..).find(|_| {
            arms.step();
            arms.now >= RAISED
        });
        assert_eq!(up, Some(13));
        let mut drawn = Blend::new(60.0, true);
        drawn.go(1.0);
        let at: Vec<f32> = (0..62)
            .map(|_| {
                drawn.step();
                drawn.now
            })
            .collect();
        assert_eq!((at[0], at[30], at[60]), (0.0, 0.5, 1.0));
        assert!((at[15] - 0.125).abs() < 1e-6 && (at[45] - 0.875).abs() < 1e-6, "{at:?}");
    }

    /// A player takes the rod in hand, casts, reels in and puts it away;
    /// what the player hears of it is each time the host's own state.
    #[test]
    fn a_rod_in_hand_lets_a_line_down_casts_it_and_takes_it_in() {
        use sw_core::space::{with_backend, Backend};
        with_backend(Backend::Bullet, || {
            // On open ground: where a player comes in there are walls.
            let Some(mut lab) = lab::Lab::new("function act(t) if t == 0 then server.setPlayerPos(1, at(8, 1, -6)) end end", &[]) else { return };
            lab.until(60);
            let word = |i: &PoolItem, at: usize| i32::from_le_bytes(i.body[at..at + 4].try_into().unwrap());
            let angler = lab.s.peers[0].character.as_ref().unwrap().id as u32;
            let does = |lab: &mut lab::Lab, state: u32| {
                let mut body = state.to_le_bytes().to_vec();
                for v in [0.5f32.sqrt(), 0.0, 0.5f32.sqrt()] {
                    body.extend(v.to_le_bytes());
                }
                lab.ask(108, body);
                let told = lab.told.iter().find(|i| i.type_id == 180).expect("180");
                assert_eq!((word(told, 0) as u32, word(told, 4) as u32), (angler, state));
            };
            let character = lab.s.peers[0].character.as_mut().unwrap();
            ch::set_slot(character, 1, Item { item: ROD, ..Item::EMPTY });
            ch::set_active(character, 1);
            let from = lab.t;
            let heard = lab.hear(from + 30, &[77, 178]);
            assert_eq!(heard.iter().map(|(t, i)| (t - from, i.type_id)).collect::<Vec<_>>(), [(13, 77), (13, 77), (13, 178)]);
            let whose = &heard[2].1;
            let (float, hook) = (word(whose, 0), word(whose, 4));
            assert_eq!(word(whose, 8) as u32, angler);
            assert_eq!([lab.object(float as u32).kind(), lab.object(hook as u32).kind()], [FLOAT, HOOK]);
            lab.until(from + 200);
            let tip = |lab: &lab::Lab| lab.s.physics.as_ref().unwrap().rod_tip(angler).unwrap();
            let span = |lab: &lab::Lab, id: i32| {
                let (a, b) = (tip(lab), lab.object(id as u32).position());
                ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
            };
            println!("hangs: tip {:.3?} float {:.3?} hook {:.3?}", tip(&lab), lab.object(float as u32).position(), lab.object(hook as u32).position());
            assert!((0.5..1.6).contains(&span(&lab, hook)), "{}", span(&lab, hook));
            assert!(lab.object(hook as u32).position()[1] < tip(&lab)[1]);
            does(&mut lab, state::DRAWS_BACK);
            lab.until(lab.t + 62);
            let before = lab.object(hook as u32).position();
            does(&mut lab, state::CASTS);
            lab.until(lab.t + 90);
            let after = lab.object(hook as u32).position();
            println!("cast: float {:.3?} hook {after:.3?}", lab.object(float as u32).position());
            assert!((after[0] - before[0]).hypot(after[2] - before[2]) > 15.0, "{before:?} {after:?}");
            does(&mut lab, state::WAITS);
            lab.until(lab.t + 60);
            let out = lab.s.physics.as_ref().unwrap().line_length(angler).unwrap();
            does(&mut lab, state::REELS);
            lab.until(lab.t + 300);
            let reeled = lab.s.physics.as_ref().unwrap().line_length(angler).unwrap();
            println!("reeled: {out} to {reeled}, hook {:.3?}", lab.object(hook as u32).position());
            assert!((out - reeled - 0.03 * 296.0).abs() < 0.1, "{out} {reeled}");
            ch::set_active(lab.s.peers[0].character.as_mut().unwrap(), 0);
            let heard = lab.hear(lab.t + 3, &[79, 178]);
            assert_eq!(heard.iter().map(|(_, i)| (i.type_id, word(i, 0))).collect::<Vec<_>>(), [(79, float), (79, hook), (178, -1)]);
            assert!(lab.s.loose.iter().all(|o| !matches!(o.body, Body::Other(FLOAT | HOOK))));
            assert!(lab.s.anglers.iter().all(|a| !a.line));
        });
    }

    /// A fish on the hook pulls from where the angler is now, the float dips
    /// when one bites, and with the hook put away the fish is off it
    /// (0x1404EE9B0, 0x1406F8DF0, `sub_1404A45C0`).
    #[test]
    fn a_fish_is_on_a_hook_as_long_as_there_is_one() {
        use sw_core::space::{with_backend, Backend};
        with_backend(Backend::Bullet, || {
            let Some(mut lab) = lab::Lab::new("function act(t) end", &[]) else { return };
            lab.s.wildlife.enabled = true;
            let character = lab.s.peers[0].character.as_mut().unwrap();
            let (angler, stood) = (character.id as u32, character.position());
            ch::set_slot(character, 1, Item { item: ROD, ..Item::EMPTY });
            ch::set_active(character, 1);
            lab.until(lab.t + 60);
            let (float, hook) = lab.s.anglers.iter().find_map(|a| Some((a.float?, a.hook?))).unwrap();
            let at = lab.object(hook).position();
            let fish = lab.s.wildlife.add(31, 0, at, [1.0, 0.0, 0.0], 1.0);
            let bites = |kind: u32| {
                let mut body: Vec<u8> = [angler, float, hook, fish, kind].iter().flat_map(|v| v.to_le_bytes()).collect();
                let mut m = [0.0f32; 16];
                (m[0], m[5], m[10], m[15]) = (1.0, 1.0, 1.0, 1.0);
                body.extend(m.iter().flat_map(|v| v.to_le_bytes()));
                body
            };
            lab.step();
            let sinks = |lab: &lab::Lab| lab.s.physics.as_ref().unwrap().movable_state(float).unwrap().1[1];
            let before = sinks(&lab);
            lab.s.hook_fish(&bites(2));
            lab.step();
            println!("the float {before} to {}", sinks(&lab));
            // Its line is taut and holds it back.
            assert!(sinks(&lab) < before - 0.1, "{before} {}", sinks(&lab));
            lab.s.hook_fish(&bites(0));
            let hooked = |lab: &lab::Lab| lab.s.wildlife.get(fish).unwrap().swim.hook;
            assert_eq!(hooked(&lab).map(|h| (h.hook, h.at)), Some((hook, stood)));
            let gone = [stood[0] + 3.0, stood[1], stood[2]];
            lab.s.peers[0].character.as_mut().unwrap().transform[12..15].copy_from_slice(&gone);
            lab.s.fish_tick(1);
            assert_eq!(hooked(&lab).map(|h| h.at), Some(gone));
            ch::set_active(lab.s.peers[0].character.as_mut().unwrap(), 0);
            lab.until(lab.t + 2);
            assert!(hooked(&lab).is_none());
        });
    }
}
