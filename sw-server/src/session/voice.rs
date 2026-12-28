//! The players' voice chat: requests 3 `send_voice_message` and 4
//! `update_voice_state` (`sub_140698FF0` cases 3 and 4, v1.15.27).
//!
//! A voice packet is passed on to every connected peer that has a player
//! record, the talker too, as event 2 `voice_message` (`sub_14015D180`):
//! the voice as it came, the talker, how far it carries and where it
//! comes from relative to the listener. It is heard directly, with a
//! range of 45 m (15 m before v1.15.33), or through the speaker that
//! carries the talker loudest to that listener (`clamp01(1 - d / speaker range)`), when that one is
//! louder than the direct voice (`clamp01(1 - d / 45)`).
//!
//! The speakers are the audio sinks of the game's list at `game+835368`
//! (made by `sub_1402225D0`: the vehicles' speakers and the handheld
//! radios, which fill them from microphones that pick up the talking
//! players within 20 m, `sub_1406AC6E0`). Those audio paths are not
//! ported: the server has no sinks, and every voice is heard directly.
//! The talking flag of request 4 is kept for them.

use super::*;

/// The direct voice's range, m (v1.15.33 `sub_1406EF370` case 3:
/// `1 - d / 45.0`, and the float `0x42340000` given to `sub_1401AD9A0`;
/// 15 in v1.15.26).
pub(super) const VOICE_RANGE: f32 = 45.0;

/// One audio sink of `game+835368` (`sub_1402225D0`, 0x30 bytes).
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

/// The route of a voice to one listener (`sub_140698FF0` case 3,
/// 0x1406997AC..): `from` is the talker's place as the loop has it -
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
        // The server has no audio sinks (see the module).
        let sinks: &[VoiceSink] = &[];
        for p in self.peers.iter_mut().filter(|p| p.update_at.is_some()) {
            let at = p.view_or_character().unwrap_or([0.0; 3]);
            let heard = route(&mut from, talker, p.peer_id, at, sinks);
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
