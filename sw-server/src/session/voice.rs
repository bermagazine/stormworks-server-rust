//! The players' voice chat: requests 3 `send_voice_message` and 4
//! `update_voice_state` (`sub_1406EF370` cases 3 and 4, v1.15.33).
//!
//! A voice packet is passed on to every connected peer that has a player
//! record, the talker too, as event 2 `voice_message` (`sub_1401AD9A0`):
//! the voice as it came, the talker, how far it carries and where it
//! comes from relative to the listener. It is heard directly, with a
//! range of 45 m (15 in v1.15.27), or through the speaker that carries the
//! talker loudest to that listener (`clamp01(1 - d / speaker range)`), when
//! that one is louder than the direct voice (`clamp01(1 - d / 45)`).
//!
//! The speakers are the audio sinks of the manager's list (`+128`, made by
//! `sub_140275820` of v1.15.33): the vehicles' speakers and headsets
//! ([`sw_core::logic::audio`]) and the handheld radios (item 19, here). The
//! microphones pick up the talking players - the flag of request 4 -
//! within 20 m at the end of each tick (`sub_140702510`).

use super::*;
use crate::character as ch;
use sw_core::chip::Composite;
use sw_core::drive::seat::{SeatParams, SeatState};
use sw_core::logic::audio::{Sink, Voice};
use sw_core::logic::signal::{RadioRecord, REC_DATA};
use sw_proto::object::Item;

/// The direct voice's range, m (`sub_1406EF370` case 3: `1 - d / 45.0`,
/// and the float `0x42340000` given to `sub_1401AD9A0`).
pub(super) const VOICE_RANGE: f32 = 45.0;

/// The handheld radio's item, and what a radio of a character has for a
/// vehicle in its key.
const RADIO: u32 = 19;
const ON_FOOT: u32 = u32::MAX;
/// How far a handheld radio reaches, m (`sub_140435360`: `+10100`).
const REACH: f32 = 500.0;
/// The seconds a full charge lasts while it is heard through: item 19 of
/// the table at 0x140B18EB0 (entry +80, set at 0x140011C7D). It goes down
/// by `charge / this * 0.016666668` a tick (`sub_14063F630`).
const LASTS: f32 = 3000.0;

/// The handheld remote control's item. It lasts as long as the radio does
/// (entry +80 of the table).
const REMOTE: u32 = 21;

/// The radio each character has (`character+10056`), which its radio and
/// its remote control work.
#[derive(Debug, Clone, PartialEq, Default)]
pub(super) struct Handheld {
    /// What the item was when last used, `None` until then: whether it
    /// transmits, its frequency, its charge out of a full one
    /// (`sub_14063BB90` cases 19 and 21).
    used: Option<(bool, i32, f32)>,
    /// What it plays. It stays where the item was last carried.
    sink: Sink,
    remote: Remote,
    /// The composite the radio sends (`+9664`): the remote control's.
    data: Composite,
}

/// The remote control: a pilot seat in the character (`+10168`), fed by
/// the keys of its player while it is switched on.
#[derive(Debug, Clone, PartialEq, Default)]
struct Remote {
    /// The character is in its seat (`+10496`).
    on: bool,
    /// Made when it is first switched on, of the game's "seat".
    params: Option<SeatParams>,
    seat: SeatState,
}

impl Handheld {
    /// Whether the player's keys go to the remote control.
    pub(super) fn remote_in_use(&self) -> bool {
        self.remote.on
    }
}

/// A new radio's charge, and a new remote control's.
fn charge() -> f32 {
    sw_core::item::kind(RADIO as i32).map_or(100.0, |k| k.charge)
}

/// What is left of an item's charge after a tick in use.
fn used_up(item: &mut Item, rate: u32) {
    item.oxygen = (item.oxygen - charge() / LASTS * rate as f32 * 0.016_666_668).max(0.0);
    item.is_active &= item.oxygen > 0.0;
}

/// Whether a radio is tuned to anything and has charge.
fn works(item: &Item) -> bool {
    item.uses as i32 != -1 && item.oxygen > 0.0
}

/// One audio sink of the manager's list (0x30 bytes).
#[derive(Debug, Clone, PartialEq)]
pub struct VoiceSink {
    /// `+0`: the peers whose voice it carries.
    pub peers: Vec<u32>,
    /// `+16`: how far it carries, m (20 when made).
    pub range: f32,
    /// `+20`: a radio's noise; the voice goes with `1 - this`.
    pub noise: f32,
    /// `+24`: where it is.
    pub position: [f32; 3],
    /// `+36`: the one peer that hears it through the sink, or -1 for all.
    pub only: i32,
}

/// What one listener is sent of a voice: range, offset, `float_48`, flag.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Heard {
    pub range: f32,
    pub offset: [f32; 3],
    pub float_48: f32,
    pub through_speaker: bool,
}

/// `sub_1400C9160`: the distance of two f64 points, the sum in its order.
fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dz = b[2] - a[2];
    ((b[1] - a[1]) * (b[1] - a[1]) + (b[0] - a[0]) * (b[0] - a[0]) + dz * dz).sqrt()
}

/// `sub_1400C8820`: the same for f32 points, in f32.
fn distance_f(a: [f32; 3], b: [f32; 3]) -> f32 {
    let dz = b[2] - a[2];
    ((b[1] - a[1]) * (b[1] - a[1]) + (b[0] - a[0]) * (b[0] - a[0]) + dz * dz).sqrt()
}

fn clamp01(v: f64) -> f64 {
    if v > 0.0 {
        if v >= 1.0 {
            1.0
        } else {
            v
        }
    } else {
        0.0
    }
}

/// The route of a voice to one listener (`sub_1406EF370` case 3): `from`
/// is the talker's place as the loop has it -
/// which the original overwrites with the speaker's place whenever a
/// listener hears the voice through one, so every later listener hears
/// it from there (kept: the original's).
pub fn route(from: &mut [f64; 3], talker: u16, listener: u16, at: [f64; 3], sinks: &[VoiceSink]) -> Heard {
    // The direct voice: (float)d, (float)(d / 45.0), 1.0 - that in f64.
    let d = distance(*from, at) as f32;
    let direct = clamp01(1.0 - f64::from((f64::from(d) / f64::from(VOICE_RANGE)) as f32));
    // The loudest sink that carries the talker.
    let mut best: Option<usize> = None;
    let mut loudest = 0.0f32;
    let here = at.map(|v| v as f32);
    for (i, sink) in sinks.iter().enumerate() {
        if !sink.peers.contains(&u32::from(talker)) {
            continue;
        }
        let v = clamp01(1.0 - f64::from(distance_f(sink.position, here) / sink.range));
        if v > f64::from(loudest) {
            loudest = v as f32;
            best = Some(i);
        }
    }
    let offset = |to: [f64; 3]| std::array::from_fn(|k| (to[k] - at[k]) as f32);
    let sink = match best {
        Some(i) if !(talker != listener && f64::from(loudest) <= direct) => &sinks[i],
        _ => return Heard { range: VOICE_RANGE, offset: offset(*from), float_48: 0.0, through_speaker: false },
    };
    *from = sink.position.map(f64::from);
    if sink.only == -1 || i32::from(listener) == sink.only {
        Heard { range: sink.range, offset: offset(*from), float_48: 1.0 - sink.noise, through_speaker: true }
    } else {
        Heard { range: VOICE_RANGE, offset: offset(*from), float_48: 0.0, through_speaker: false }
    }
}

impl Sessions {
    /// Request 3 `send_voice_message` (`blob@16 u32@32`): only from a
    /// player with a character; to every peer with a player record, the
    /// talker too, each with its route (event 2).
    pub(super) fn send_voice(&mut self, index: usize, body: &[u8]) {
        let mut r = sw_proto::Reader::new(body);
        let data = r.blob();
        let dword_30 = r.u32().unwrap_or(0);
        if self.peers[index].character.is_none() {
            return;
        }
        let talker = self.peers[index].peer_id;
        // Peer +64. UNVERIFIED for a peer that has said nowhere yet: the
        // original's +64 is then what the record was made with.
        let mut from = self.peers[index].view_or_character().unwrap_or([0.0; 3]);
        let vehicles = self.world.iter().flat_map(|w| w.spawned()).filter_map(|v| v.logic.as_ref()).flat_map(|l| l.audio().sinks());
        let carried = self.peers.iter().map(|p| &p.radio.sink).filter(|s| !s.peers.is_empty());
        let sinks: Vec<VoiceSink> = vehicles
            .chain(carried)
            .map(|s| VoiceSink { peers: s.peers.clone(), range: s.range, noise: s.quality, position: s.at, only: s.only })
            .collect();
        for p in self.peers.iter_mut().filter(|p| p.update_at.is_some()) {
            let at = p.view_or_character().unwrap_or([0.0; 3]);
            let heard = route(&mut from, talker, p.peer_id, at, &sinks);
            let event = Event::VoiceMessage {
                data: data.clone(),
                str_20: Vec::new(),
                dword_30,
                peer_id: u32::from(talker),
                range: heard.range,
                offset: heard.offset,
                float_48: heard.float_48,
                through_speaker: heard.through_speaker,
            };
            send_event(p, &event, &mut self.log);
        }
    }

    /// Event 40 `on_use_inventory_equipment` on the server's own copy of a
    /// character: its radio goes as the item says (`sub_14063BB90`). A
    /// remote control switched on takes the player's keys from the seat it
    /// sits in, all of which that lets go; switched off it lets go itself
    /// and sends nothing.
    pub(super) fn equipment_used(&mut self, character: u32, item: &Item) {
        if !matches!(item.item, RADIO | REMOTE) {
            return;
        }
        let Some(p) = self.peers.iter_mut().find(|p| p.character.as_ref().is_some_and(|c| c.id as u32 == character)) else { return };
        p.radio.used = Some((item.is_active, item.uses as i32, item.oxygen / charge()));
        if item.item == RADIO {
            return;
        }
        let analog = self.seats.block(character).is_some_and(|b| b.analog);
        let remote = &mut p.radio.remote;
        remote.on = item.is_active;
        if remote.params.is_none() {
            let seat = self.catalog.as_mut().and_then(|c| c.get("seat").ok());
            remote.params = Some(seat.map_or_else(SeatParams::default, |d| SeatParams::of(&d)));
        }
        if !item.is_active {
            remote.seat.input.let_go(analog);
            p.radio.data = Composite::default();
        } else if let Some(sitting) = self.seats.seat_of(character) {
            let vehicle = self.world.as_mut().and_then(|w| w.spawned_mut().iter_mut().find(|v| v.id == sitting.place.vehicle));
            if let Some(input) = vehicle.and_then(|v| v.logic.as_mut()).and_then(|l| l.seat_input(sitting.seat)) {
                input.let_go(analog);
            }
        }
    }

    /// The remote controls' tick (`sub_140445A90`, `sub_14063F630` case
    /// 21): the seat in each takes its player's keys, and what it gives is
    /// what the character's radio sends while the item is on and charged.
    fn remote_controls(&mut self, rate: u32) {
        for p in &mut self.peers {
            let Some(character) = p.character.as_mut() else { continue };
            let Handheld { remote, data, .. } = &mut p.radio;
            if remote.on {
                if let Some(block) = self.seats.block(character.id as u32) {
                    sw_core::drive::seat::feed(block, true, &mut remote.seat.input);
                }
            }
            // A seat never made has no nodes, and nothing asks for more of it.
            let Some(params) = &remote.params else { continue };
            for slot in 1..=ch::SLOTS {
                let Some(mut item) = ch::slot(character, slot).filter(|i| i.item == REMOTE) else { continue };
                sw_core::drive::seat::tick(params, &mut remote.seat, remote.on);
                if works(&item) && item.is_active {
                    *data = remote.seat.data();
                    used_up(&mut item, rate);
                    ch::set_slot(character, slot, item);
                }
            }
        }
    }

    /// The handheld radios' tick (`sub_14063F630` case 19): one that is
    /// switched on sends its player, any other plays what it hears where
    /// the player stands. It loses charge while it does either.
    pub(super) fn handheld_radios(&mut self) {
        let rate = self.clock_rate();
        self.remote_controls(rate);
        let Some(physics) = self.physics.as_mut() else { return };
        for p in &mut self.peers {
            let Some(character) = p.character.as_mut() else { continue };
            let mut held = false;
            let mut sends = None;
            for item in (1..=ch::SLOTS).filter_map(|slot| ch::slot(character, slot)).filter(|i| i.item == RADIO) {
                held = true;
                if works(&item) && item.is_active {
                    sends = Some(Voice { peers: vec![u32::from(p.peer_id)], quality: 1.0 });
                }
            }
            let at = character.position();
            // A radio never used has no power (`sub_140435360`): nothing
            // hears it, and it nothing.
            let heard = p.radio.used.and_then(|(transmitting, frequency, power)| {
                let record = RadioRecord {
                    key: (ON_FOOT, character.id as u32),
                    flags: REC_DATA,
                    frequency,
                    range: REACH,
                    power,
                    position: at,
                    dish: [0.0; 3],
                    transmitting,
                    data: p.radio.data,
                };
                physics.board_mut().handheld(record, sends.filter(|_| transmitting))
            });
            if !held {
                continue;
            }
            let voice = heard.unwrap_or_default();
            let sink = &mut p.radio.sink;
            for slot in 1..=ch::SLOTS {
                let Some(mut item) = ch::slot(character, slot).filter(|i| i.item == RADIO) else { continue };
                if !works(&item) || item.is_active {
                    sink.peers.clear();
                } else {
                    sink.peers.clone_from(&voice.peers);
                    sink.quality = voice.quality;
                    sink.at = at.map(|v| v as f32);
                }
                if works(&item) && (item.is_active || sink.carries) {
                    used_up(&mut item, rate);
                    ch::set_slot(character, slot, item);
                }
            }
        }
    }

    /// The end of the tick for the microphones and speakers: who talks
    /// where.
    pub(super) fn gather_voices(&mut self) {
        let talkers: Vec<(u16, [f64; 3])> =
            self.peers.iter().filter(|p| p.talking).filter_map(|p| Some((p.peer_id, p.character.as_ref()?.position()))).collect();
        for logic in self.world.iter_mut().flat_map(|w| w.spawned_mut()).filter_map(|v| v.logic.as_mut()).filter(|l| !l.audio().is_empty()) {
            logic.gather_voices(&talkers);
        }
        for p in &mut self.peers {
            p.radio.sink.carries = !p.radio.sink.peers.is_empty();
        }
    }

    /// Request 4 `update_voice_state` (case 4): every player whose name is
    /// the talker's and who has a character gets the flag (`character+1004`)
    /// - by name, so two players of one name share it (the original's).
    pub(super) fn update_voice_state(&mut self, index: usize, active: bool) {
        let name = self.peers[index].name.clone();
        for p in self.peers.iter_mut().filter(|p| p.name == name && p.character.is_some()) {
            p.talking = active;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sink(peers: &[u32], range: f32, position: [f32; 3], only: i32) -> VoiceSink {
        VoiceSink { peers: peers.to_vec(), range, noise: 0.25, position, only }
    }

    /// Without speakers a voice carries 45 m and comes from where the
    /// talker is, to the talker himself too.
    #[test]
    fn a_voice_is_heard_directly_from_where_the_talker_is() {
        let mut from = [10.0, 2.0, -5.0];
        let heard = route(&mut from, 1, 2, [13.0, 2.0, -1.0], &[]);
        assert_eq!(heard, Heard { range: 45.0, offset: [-3.0, 0.0, -4.0], float_48: 0.0, through_speaker: false });
        let own = route(&mut from, 1, 1, [10.0, 2.0, -5.0], &[]);
        assert_eq!(own.offset, [0.0; 3]);
        // However far: the range is the client's to apply.
        let far = route(&mut from, 1, 3, [1010.0, 2.0, -5.0], &[]);
        assert_eq!((far.range, far.offset), (45.0, [-1000.0, 0.0, 0.0]));
    }

    /// A third of the voice is left 30 m from the talker: a speaker of 80 m
    /// is louder there only within 53.3 m.
    #[test]
    fn the_voice_itself_counts_to_45_m() {
        let from = [0.0; 3];
        let through = |x: f32| route(&mut { from }, 1, 2, [30.0, 0.0, 0.0], &[sink(&[1], 80.0, [x, 0.0, 0.0], -1)]).through_speaker;
        assert!(!through(30.0 + 54.0));
        assert!(through(30.0 + 53.0));
    }

    /// A speaker that carries the talker louder than his own voice is
    /// heard instead, from where it is; a speaker for one peer only gives
    /// the others its place with the plain range; the talker's place is
    /// the speaker's for the listeners after (the original's).
    #[test]
    fn a_louder_speaker_carries_the_voice_from_its_place() {
        let speakers = [sink(&[1], 100.0, [500.0, 0.0, 0.0], -1), sink(&[1], 100.0, [-500.0, 0.0, 0.0], 3)];
        let mut from = [0.0, 0.0, 0.0];
        // Far from the talker (silent directly), 10 m from the speaker.
        let heard = route(&mut from, 1, 2, [490.0, 0.0, 0.0], &speakers);
        assert_eq!(heard, Heard { range: 100.0, offset: [10.0, 0.0, 0.0], float_48: 0.75, through_speaker: true });
        assert_eq!(from, [500.0, 0.0, 0.0]);
        // Near the second speaker, which is only for peer 3: peer 4 hears
        // it as a plain voice from there.
        let mut from = [0.0, 0.0, 0.0];
        let other = route(&mut from, 1, 4, [-495.0, 0.0, 0.0], &speakers);
        assert_eq!(other, Heard { range: 45.0, offset: [-5.0, 0.0, 0.0], float_48: 0.0, through_speaker: false });
        let three = route(&mut from, 1, 3, [-495.0, 0.0, 0.0], &speakers);
        assert!(three.through_speaker);
        // A speaker that does not carry the talker counts for nothing;
        // one quieter than the voice itself neither, but for the talker.
        let mut from = [0.0, 0.0, 0.0];
        assert!(!route(&mut from, 7, 2, [490.0, 0.0, 0.0], &speakers).through_speaker);
        let near = [sink(&[1], 100.0, [60.0, 0.0, 0.0], -1)];
        assert!(!route(&mut from, 1, 2, [1.0, 0.0, 0.0], &near).through_speaker);
        assert!(route(&mut from, 1, 1, [1.0, 0.0, 0.0], &near).through_speaker);
    }
}
