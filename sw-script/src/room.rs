//! What the scripts of a vehicle may take together.
//!
//! *Memory*, always: any player may bring a script, and all of them live in
//! this one process. The original has no bound (844 bytes of a vehicle
//! held 953 MB) and dies of it; here the script that wants more than there
//! is gets Lua's own error, "not enough memory", which stops it as any
//! other does. The bounds are far above what a script of 8 KB is known to
//! hold. There are some for one script, for a vehicle's, for those of all
//! vehicles one player spawned, and for all; and whatever the others hold,
//! a player's have their least, so that nobody's scripts end because
//! another's hold all there is.
//!
//! *Time to load*, only with a lowered limit (`--lua-guard`): one document
//! may have thousands of scripts whose texts do not end. They share an
//! allowance ([`Loading`]), after which the rest are not begun.

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering::Relaxed};
use std::sync::{Arc, Mutex, PoisonError, Weak};
use std::time::{Duration, Instant};

/// How much memory the scripts of one kind may hold, and what they do.
#[derive(Debug)]
pub struct Memory {
    /// The most of one script, of a vehicle's, of a player's vehicles' and
    /// of all.
    pub script: usize,
    vehicle: usize,
    player: usize,
    together: usize,
    /// What a player's may hold when all of them have `together`, up to
    /// `utmost`; and those of a vehicle that is nobody's.
    player_least: usize,
    vehicle_least: usize,
    utmost: usize,
    /// A script is not begun with less left.
    begin: usize,
    held: AtomicUsize,
    players: Mutex<BTreeMap<u64, Weak<Player>>>,
}

/// The microcontrollers' scripts. A state of Lua's with what a script sees
/// takes a third of what one is not begun without.
pub static CHIPS: Memory = Memory::new([128 << 20, 256 << 20, 512 << 20, 2 << 30], [64 << 20, 8 << 20], 4 << 30, 64 << 10);
/// Those of mods' parts.
pub static PARTS: Memory = Memory::new([64 << 20, 128 << 20, 192 << 20, 512 << 20], [16 << 20, 4 << 20], 1 << 30, 256 << 10);
/// How much more or less a script has to hold for it to be counted anew.
const COUNTED: usize = 64 << 10;

impl Memory {
    const fn new([script, vehicle, player, together]: [usize; 4], [player_least, vehicle_least]: [usize; 2], utmost: usize, begin: usize) -> Memory {
        Memory { script, vehicle, player, together, player_least, vehicle_least, utmost, begin, held: AtomicUsize::new(0), players: Mutex::new(BTreeMap::new()) }
    }

    /// The room of a vehicle that `payer` spawned; 0 for nobody.
    pub fn room(&'static self, payer: u64) -> Arc<Room> {
        let alone = || Arc::new(Player::new(self.vehicle_least));
        let player = if payer == 0 { alone() } else { self.player(payer) };
        Arc::new(Room { of: self, held: AtomicUsize::new(0), player })
    }

    fn player(&self, payer: u64) -> Arc<Player> {
        let mut players = self.players.lock().unwrap_or_else(PoisonError::into_inner);
        if let Some(player) = players.get(&payer).and_then(Weak::upgrade) {
            return player;
        }
        // Who has no scripts left is forgotten as another comes.
        players.retain(|_, player| player.strong_count() > 0);
        let player = Arc::new(Player::new(self.player_least));
        players.insert(payer, Arc::downgrade(&player));
        player
    }

    /// How much more the scripts of a vehicle that hold `own` may take while
    /// those of its player hold `his`, who has at least `least`, and all of
    /// them `all`.
    fn left(&self, own: usize, his: usize, least: usize, all: usize) -> usize {
        let least = least.saturating_sub(his).min(self.utmost.saturating_sub(all));
        let most = self.player.saturating_sub(his).min(self.together.saturating_sub(all));
        self.vehicle.saturating_sub(own).min(most.max(least))
    }
}

/// What the scripts of one player's vehicles hold.
#[derive(Debug)]
struct Player {
    held: AtomicUsize,
    least: usize,
    /// The time they took aside of their ticks that is not paid back, and
    /// up to when it is.
    aside: Mutex<(Duration, Instant)>,
}

/// How much of that there may be at once. Half of the time that goes by is
/// paid back.
const ASIDE_MOST: Duration = Duration::from_millis(100);

impl Player {
    fn new(least: usize) -> Player {
        Player { held: AtomicUsize::new(0), least, aside: Mutex::new((Duration::ZERO, Instant::now())) }
    }

    /// What is owed at `now`, with `more`.
    fn owes(&self, now: Instant, more: Duration) -> Duration {
        let mut aside = self.aside.lock().unwrap_or_else(PoisonError::into_inner);
        let paid = now.saturating_duration_since(aside.1) / 2;
        *aside = (aside.0.saturating_sub(paid) + more, now);
        aside.0
    }
}

/// The memory of one vehicle's scripts.
#[derive(Debug)]
pub struct Room {
    of: &'static Memory,
    held: AtomicUsize,
    player: Arc<Player>,
}

/// That of a vehicle's microcontrollers, which is nobody's.
impl Default for Room {
    fn default() -> Room {
        Arc::into_inner(CHIPS.room(0)).expect("just made")
    }
}

impl Room {
    /// What the vehicle's scripts hold.
    pub fn held(&self) -> usize {
        self.held.load(Relaxed)
    }

    /// What the scripts of all its player's vehicles hold.
    pub fn players(&self) -> usize {
        self.player.held.load(Relaxed)
    }

    /// Runs something of one of its scripts that is not its tick: when a
    /// player's vehicles are told, saved or let go, all of them are called,
    /// each within its own limit only. `None`, and not run, while they owe
    /// too much time.
    pub(crate) fn aside<R>(&self, work: impl FnOnce() -> R) -> Option<R> {
        let began = Instant::now();
        if self.player.owes(began, Duration::ZERO) >= ASIDE_MOST {
            return None;
        }
        let result = work();
        let ended = Instant::now();
        self.player.owes(ended, ended - began);
        Some(result)
    }

    #[cfg(test)]
    pub(crate) fn owe(&self, time: Duration) {
        self.player.owes(Instant::now(), time);
    }

    fn left(&self) -> usize {
        self.of.left(self.held(), self.player.held.load(Relaxed), self.player.least, self.of.held.load(Relaxed))
    }
}

/// What one script holds of its vehicle's [`Room`]; given back when
/// dropped.
#[derive(Debug)]
pub(crate) struct Held {
    room: Arc<Room>,
    bytes: usize,
}

impl Held {
    pub(crate) fn none(room: Arc<Room>) -> Held {
        Held { room, bytes: 0 }
    }

    pub(crate) fn bytes(&self) -> usize {
        self.bytes
    }

    pub(crate) fn room(&self) -> &Arc<Room> {
        &self.room
    }

    /// Whether there is room to begin a script.
    pub(crate) fn has_room(&self) -> bool {
        self.room.left() >= self.room.of.begin
    }

    /// Whether `more` bytes still fit.
    pub(crate) fn fits(&self, more: usize) -> bool {
        self.room.left() >= more
    }

    /// The most its state may hold now. (Scripts that run side by side do
    /// not see what the others take until their calls are over.)
    pub(crate) fn limit(&self) -> usize {
        (self.bytes + self.room.left()).clamp(1, self.room.of.script)
    }

    /// It holds so many bytes now.
    pub(crate) fn hold(&mut self, bytes: usize) {
        let had = std::mem::replace(&mut self.bytes, bytes);
        for of in [&self.room.of.held, &self.room.held, &self.room.player.held] {
            of.fetch_add(bytes, Relaxed);
            of.fetch_sub(had, Relaxed);
        }
    }

    /// The same, when it is worth it.
    pub(crate) fn hold_about(&mut self, bytes: usize) {
        if bytes.abs_diff(self.bytes) >= COUNTED {
            self.hold(bytes);
        }
    }
}

impl Drop for Held {
    fn drop(&mut self) {
        self.hold(0);
    }
}

/// How long the scripts of one document may take to load altogether: well
/// over the 300 scripts of 6 to 18 ms each of the largest honest build
/// known. One that was stopped at its own limit counts for an eighth of it.
const LOAD_MOST: Duration = Duration::from_secs(20);

/// What the scripts of one document have taken to load, in microseconds.
#[derive(Debug, Default)]
pub struct Loading(AtomicU64);

impl Loading {
    pub(crate) fn is_over(&self) -> bool {
        self.0.load(Relaxed) >= LOAD_MOST.as_micros() as u64
    }

    pub(crate) fn took(&self, time: Duration, stopped: bool) {
        let counts = if stopped { time.max(LOAD_MOST / 8) } else { time };
        self.0.fetch_add(counts.as_micros() as u64, Relaxed);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_player_has_his_least_until_all_is_gone() {
        const MIB: usize = 1 << 20;
        let left = |own: usize, his: usize, all: usize| CHIPS.left(own * MIB, his * MIB, CHIPS.player_least, all * MIB) / MIB;
        assert_eq!([left(0, 0, 0), left(250, 250, 250), left(256, 256, 256)], [256, 6, 0]);
        // What his other vehicles have is his too.
        assert_eq!([left(0, 500, 500), left(0, 512, 512)], [12, 0]);
        // The others have it all.
        assert_eq!([left(0, 0, 2047), left(20, 40, 2048), left(20, 64, 2100)], [64, 24, 0]);
        assert_eq!([left(0, 0, 4090), left(0, 0, 4096)], [6, 0]);
        // Nobody's have less.
        assert_eq!(CHIPS.left(0, 0, CHIPS.vehicle_least, 2100 * MIB), 8 * MIB);
    }

    /// However many vehicles one player has, their scripts hold what is his
    /// together, and another's do not feel it.
    #[test]
    fn a_players_vehicles_share_their_memory() {
        let (his, another) = (0x5157_0001, 0x5157_0002);
        let mut all: Vec<Held> = (0..8).map(|_| Held::none(CHIPS.room(his))).collect();
        for held in &mut all {
            for _ in 0..4 {
                let more = held.room.left().min(64 << 20);
                held.hold(held.bytes + more);
            }
        }
        assert_eq!(all.iter().map(Held::bytes).sum::<usize>(), CHIPS.player);
        assert!(!Held::none(CHIPS.room(his)).has_room());
        assert_eq!(Held::none(CHIPS.room(another)).limit(), CHIPS.script);
        drop(all);
        assert_eq!(Held::none(CHIPS.room(his)).limit(), CHIPS.script);
        let known = CHIPS.players.lock().unwrap().len();
        drop(CHIPS.room(0x5157_0003));
        assert!(CHIPS.players.lock().unwrap().len() <= known, "those without a script are forgotten");
    }

    #[test]
    fn what_is_taken_aside_is_paid_back() {
        let player = Player::new(0);
        let start = Instant::now();
        let ms = Duration::from_millis;
        assert_eq!(player.owes(start, ms(500)), ms(500));
        assert_eq!(player.owes(start + ms(200), ms(0)), ms(400));
        assert_eq!(player.owes(start + ms(100), ms(10)), ms(410), "never back");
        assert_eq!(player.owes(start + ms(2000), ms(0)), ms(0));
    }

    #[test]
    fn what_a_script_held_is_given_back() {
        let room = Arc::new(Room::default());
        let mut one = Held::none(room.clone());
        one.hold(200 << 20);
        assert_eq!((room.held(), one.limit()), (200 << 20, CHIPS.script));
        let mut two = Held::none(room.clone());
        assert_eq!(two.limit(), 56 << 20);
        two.hold(56 << 20);
        assert!(!two.has_room() && !two.fits(1));
        drop(one);
        assert!(room.held() == 56 << 20 && two.has_room());
        drop(two);
        assert_eq!(room.held(), 0);
    }
}
