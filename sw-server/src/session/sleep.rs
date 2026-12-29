//! Sleeping through the night: request 51 `set_sleep` (v1.15.33
//! `sub_1406EF370` case 0x33). A client says whether its player lies in a
//! bed and wants to sleep; when everybody in the game does, the world's
//! clock runs 400 times faster until somebody gets up. Measured on the
//! original (2026-12-28): the clock, the addons' `onTick`, a research.

use super::*;

/// The clock's rate while everybody sleeps (`sub_1406F8DF0` case 0xA: the
/// server's own peer puts it into `game+839984`), 1 otherwise.
pub(crate) const SLEEPING_RATE: u32 = 400;

impl Sessions {
    /// How many ticks of its own the world's clock goes on in one network
    /// tick (`world+766160`).
    pub(super) fn clock_rate(&self) -> u32 {
        if self.everyone_sleeps {
            SLEEPING_RATE
        } else {
            1
        }
    }

    /// The clock's count of its ticks (`world+766164`): the network tick,
    /// and what it ran ahead of it while everybody slept.
    pub(super) fn clock_elapsed(&self) -> u32 {
        self.network_tick.wrapping_add(self.slept)
    }

    /// Request 51: the sender's flag is kept (`peer+636`), and when now all
    /// players in the game sleep, or no longer all, everybody is told event
    /// 10. It is looked at only here and when somebody joins: when the last
    /// one awake leaves, the others go on lying awake until one of them asks
    /// again (the original's).
    pub(super) fn sleep_request(&mut self, index: usize, asleep: bool) {
        self.peers[index].asleep = asleep;
        let all = self.peers.iter().filter(|p| p.state == PeerState::Loaded).all(|p| p.asleep);
        if all == self.everyone_sleeps {
            return;
        }
        self.everyone_sleeps = all;
        self.tell_everyone(&Event::SetSleep { on: all });
        let what = if all { "everybody sleeps: the time runs 400 times faster" } else { "somebody is awake: the time runs as usual" };
        self.info(what.to_owned());
    }

    /// Somebody joined: the time runs as usual again, and everybody in the
    /// game is told so (`sub_1406EC5A0`, its end); the newcomer has it with
    /// the world.
    pub(super) fn woken_by_newcomer(&mut self, newcomer: PeerId) {
        self.everyone_sleeps = false;
        for p in self.peers.iter_mut().filter(|p| p.peer_id != newcomer && p.state == PeerState::Loaded && p.update_at.is_some()) {
            send_event(p, &Event::SetSleep { on: false }, &mut self.log);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::players::tests::{of_type, other, tick, two_in_the_world};
    use super::*;
    use crate::handshake::tests::good_handshake;

    /// The night passes 400 times faster once both sleep, the weather's
    /// clock with it; one getting up or joining ends it.
    #[test]
    fn the_night_passes_fast_when_everybody_sleeps() {
        let (mut s, cfg) = two_in_the_world();
        s.set_game(None, false, 30);
        let sleep = |peer: PeerId, on: bool| other(peer, 51, vec![u8::from(on)]);
        let at = |s: &Sessions| (s.time_of_day, s.clock_elapsed());
        // One asleep: nothing happens.
        let out = tick(&mut s, &cfg, 1, 42, &[sleep(1, true)]);
        assert!(of_type(&out, 1, 10).is_empty());
        let (time, elapsed) = at(&s);
        // Both: everybody is told, and from the next tick the clock runs.
        let out = tick(&mut s, &cfg, 2, 43, &[sleep(2, true)]);
        assert_eq!((of_type(&out, 1, 10), of_type(&out, 2, 10)), (vec![vec![1u8]], vec![vec![1u8]]));
        assert_eq!(at(&s), (time + 1, elapsed + 1));
        let out = tick(&mut s, &cfg, 1, 42, &[]);
        assert_eq!(at(&s), (time + 401, elapsed + 401));
        // Told once, not with every tick or every request.
        assert!(of_type(&out, 1, 10).is_empty());
        let out = tick(&mut s, &cfg, 1, 42, &[sleep(1, true)]);
        assert!(of_type(&out, 1, 10).is_empty());
        assert_eq!(at(&s), (time + 801, elapsed + 801));
        // With the time standing the weather still runs.
        s.time_stands = true;
        tick(&mut s, &cfg, 1, 42, &[]);
        assert_eq!(at(&s), (time + 801, elapsed + 1201));
        s.time_stands = false;
        // One gets up.
        let out = tick(&mut s, &cfg, 1, 42, &[sleep(1, false)]);
        assert_eq!((of_type(&out, 1, 10), of_type(&out, 2, 10)), (vec![vec![0u8]], vec![vec![0u8]]));
        let (time, elapsed) = at(&s);
        tick(&mut s, &cfg, 1, 42, &[]);
        assert_eq!(at(&s), (time + 1, elapsed + 1));
        assert_eq!(s.counters.unhandled_requests, 0);

        // Asleep again, and somebody joins: they are told the time runs as
        // usual, though they still lie in their beds.
        tick(&mut s, &cfg, 1, 42, &[sleep(1, true)]);
        tick(&mut s, &cfg, 3, 44, &[Message::Handshake(good_handshake())]);
        let out = tick(&mut s, &cfg, 3, 44, &[Message::SetLoaded]);
        assert_eq!((of_type(&out, 1, 10), of_type(&out, 2, 10)), (vec![vec![0u8]], vec![vec![0u8]]));
        assert_eq!(s.clock_rate(), 1);
        // When the newcomer leaves they stay awake until one asks again.
        tick(&mut s, &cfg, 3, 44, &[Message::Disconnect]);
        assert_eq!(s.clock_rate(), 1);
        let out = tick(&mut s, &cfg, 2, 43, &[sleep(2, true)]);
        assert_eq!(of_type(&out, 1, 10), [vec![1u8]]);
        assert_eq!(s.clock_rate(), 400);
    }

    /// The second value of message 9 is the weather's clock (`game+839988`,
    /// `sub_1406EC5A0`; a client puts it into its own, `sub_1406F8030` case
    /// 9), which a slept night puts ahead of the network's tick.
    #[test]
    fn a_newcomer_is_given_the_clock_the_night_ran_ahead() {
        let (mut s, cfg) = two_in_the_world();
        s.set_game(None, false, 30);
        for peer in [1, 2] {
            tick(&mut s, &cfg, peer, 41 + u64::from(peer), &[other(peer, 51, vec![1])]);
        }
        for _ in 0..3 {
            tick(&mut s, &cfg, 1, 42, &[]);
        }
        tick(&mut s, &cfg, 3, 44, &[Message::Handshake(good_handshake())]);
        let out = tick(&mut s, &cfg, 3, 44, &[Message::SetLoaded]);
        let told = out.iter().filter(|o| o.peer_id == 3).flat_map(|o| &o.messages).find_map(|m| match m {
            Message::SetNetworkTick { tick, dword_14 } => Some((*tick, *dword_14)),
            _ => None,
        });
        let (network, clock) = told.expect("a set_network_tick");
        let ahead = s.clock_elapsed() - s.network_tick;
        assert!(ahead > 1000);
        assert_eq!(clock, network + ahead - 1, "the newcomer's clock is {ahead} ticks behind everybody's");
    }

    /// The addons' `onTick` is given the clock's rate, and the vehicles'
    /// parts charge by it.
    #[test]
    fn addons_and_vehicles_are_told_how_fast_the_time_runs() {
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let script = "function onTick(game_ticks) ticks = game_ticks end";
        s.set_addons(&cfg, vec![("Clock".into(), "missions/clock".into(), script.as_bytes().to_vec())]);
        let sleep = |peer: PeerId, on: bool| other(peer, 51, vec![u8::from(on)]);
        let told = |s: &mut Sessions| {
            let ticks = s.addons().unwrap().list()[0].global_number("ticks").unwrap();
            (ticks, s.physics.as_mut().unwrap().board_mut().clock_rate())
        };
        tick(&mut s, &cfg, 1, 42, &[sleep(1, true)]);
        assert_eq!(told(&mut s), (1.0, 1));
        // From the tick after the one event 10 is told in, as measured.
        tick(&mut s, &cfg, 2, 43, &[sleep(2, true)]);
        assert_eq!(told(&mut s), (1.0, 1));
        tick(&mut s, &cfg, 1, 42, &[]);
        assert_eq!(told(&mut s), (400.0, 400));
        tick(&mut s, &cfg, 1, 42, &[sleep(1, false)]);
        assert_eq!(told(&mut s), (400.0, 400));
        tick(&mut s, &cfg, 1, 42, &[]);
        assert_eq!(told(&mut s), (1.0, 1));
    }
}
