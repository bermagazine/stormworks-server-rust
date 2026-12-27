//! Which library moves the world: rapier (the default) or the original's
//! own Bullet 2.87 (`sw-bullet`, built with the feature `bullet`), so that
//! one program can run a scenario under both and hold them against a
//! recording of the original.
//!
//! The choice is made when a [`super::Space`] is made and holds for its
//! life. Under Bullet the space keeps its rapier bodies as a shadow that is
//! never stepped: they carry what the rest of the space reads and writes
//! (poses, speeds, forces pushed, the water's forces, damping, gravity,
//! sleep), copied to Bullet before each step and back after it, so that
//! everything that is not the rigid-body solver stays one and the same
//! code for both.

use std::cell::Cell;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicU8, Ordering};

/// The library that steps a [`super::Space`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Backend {
    Rapier,
    Bullet,
}

/// The library new spaces are made with, for the whole program: 0 rapier,
/// 1 Bullet ([`set_backend`]); 2, as it starts, what the environment says
/// (`SW_PHYSICS=bullet`, for running the tests under Bullet), else rapier.
/// A thread may choose for itself ([`with_backend`]).
pub static BACKEND: AtomicU8 = AtomicU8::new(2);

/// What `SW_PHYSICS` asks for, read once.
fn from_environment() -> Backend {
    static ASKED: std::sync::OnceLock<Backend> = std::sync::OnceLock::new();
    *ASKED.get_or_init(|| match std::env::var("SW_PHYSICS") {
        Ok(v) if v.eq_ignore_ascii_case("bullet") && BULLET_BUILT => Backend::Bullet,
        _ => Backend::Rapier,
    })
}
/// Bullet's sub-steps a second for new spaces: 60, 120 or 180 (1, 2 or 3
/// sub-steps a tick; the original's `physics_timestep`, automatic and all
/// three seen in recordings - `bullet_solver.md`, B.1 and H).
pub static BULLET_RATE: AtomicU32 = AtomicU32::new(180);
/// Whether, under Bullet, the ground's triangles get the game's contact
/// callback for tile meshes (`read_collisions.md` 2.1, `sub_1400F3F20`): a
/// contact normal against a triangle's face is reflected about its plane.
/// On, as the original's tiles (flags 0x28). Off: plain two-sided
/// triangles.
pub static BULLET_ORIENTED_GROUND: AtomicBool = AtomicBool::new(true);
/// Whether this program was built with Bullet.
pub const BULLET_BUILT: bool = cfg!(feature = "bullet");

/// **Not the original's**, off (0) by default: the closing (m in one
/// sub-step) above which two moving bodies under Bullet are swept against
/// each other so that fast vehicles - missiles - meet instead of passing
/// through each other (`sw_bullet::World::set_fast_contacts`,
/// `reference/notes/fast_crossing.md`). The bits of an `f64`; the server's
/// `--fast-contacts`.
pub static FAST_CONTACTS: AtomicU64 = AtomicU64::new(0);

/// Diagnostics only (the comparison's `SW_OFF`): forces left out, one bit
/// each ([`OFF_KEEL_PLATE`] ..). 0, all on, everywhere else.
pub static FORCES_OFF: AtomicU32 = AtomicU32::new(0);
/// A keel's plate in the water; any other class-18 plate in the water; a
/// keel's 1000 N weight, its couple, its hold; a class-18 plate in the air;
/// a sail's pushes on its ropes' nodes and on its corners' bodies.
pub const OFF_KEEL_PLATE: u32 = 1;
pub const OFF_PLATE: u32 = 2;
pub const OFF_KEEL_WEIGHT: u32 = 4;
pub const OFF_KEEL_COUPLE: u32 = 8;
pub const OFF_KEEL_HOLD: u32 = 16;
pub const OFF_AIR_PLATE: u32 = 32;
pub const OFF_SAIL_NODES: u32 = 64;
pub const OFF_SAIL_CORNERS: u32 = 128;
/// Not a force: each class-18 plate's tick printed (`plate ...` lines).
pub const TRACE_PLATES: u32 = 256;
/// For before/after comparisons only: a keel's hold and the gyro go by
/// the frame's point (the grid's origin) instead of the centre of mass,
/// as before 2026-11-22.
pub const OLD_FRAME_POINT: u32 = 512;
/// The names `SW_OFF` takes, comma separated, for these bits.
pub const OFF_NAMES: [(&str, u32); 10] = [
    ("trace_plates", TRACE_PLATES),
    ("old_frame_point", OLD_FRAME_POINT),
    ("keel_plate", OFF_KEEL_PLATE),
    ("plate", OFF_PLATE),
    ("keel_weight", OFF_KEEL_WEIGHT),
    ("keel_couple", OFF_KEEL_COUPLE),
    ("keel_hold", OFF_KEEL_HOLD),
    ("air_plate", OFF_AIR_PLATE),
    ("sail_nodes", OFF_SAIL_NODES),
    ("sail_corners", OFF_SAIL_CORNERS),
];

/// Diagnostics: a line to the file `SW_TRACE_TO` (nothing without it).
pub fn trace(line: &str) {
    use std::io::Write;
    static TO: std::sync::OnceLock<Option<std::sync::Mutex<std::fs::File>>> = std::sync::OnceLock::new();
    if let Some(to) = TO.get_or_init(|| std::env::var("SW_TRACE_TO").ok().and_then(|p| std::fs::File::create(p).ok()).map(std::sync::Mutex::new)) {
        if let Ok(mut f) = to.lock() {
            let _ = writeln!(f, "{line}");
        }
    }
}

/// Whether the forces of `bit` are left out ([`FORCES_OFF`]).
#[inline]
pub fn off(bit: u32) -> bool {
    FORCES_OFF.load(Ordering::Relaxed) & bit != 0
}

thread_local! {
    static CHOSEN: Cell<Option<Backend>> = const { Cell::new(None) };
    static CHOSEN_BULLET: Cell<Option<(u32, bool, bool)>> = const { Cell::new(None) };
    static CHOSEN_FAST: Cell<Option<f64>> = const { Cell::new(None) };
}

/// [`FAST_CONTACTS`] for a space made now on this thread
/// ([`with_fast_contacts`]); 0 is off.
pub fn fast_contacts() -> f64 {
    CHOSEN_FAST.with(|c| c.get()).unwrap_or_else(|| f64::from_bits(FAST_CONTACTS.load(Ordering::Relaxed)))
}

/// Runs `f` with [`FAST_CONTACTS`] chosen for this thread alone.
pub fn with_fast_contacts<R>(threshold: f64, f: impl FnOnce() -> R) -> R {
    let before = CHOSEN_FAST.with(|c| c.replace(Some(threshold)));
    struct Restore(Option<f64>);
    impl Drop for Restore {
        fn drop(&mut self) {
            CHOSEN_FAST.with(|c| c.set(self.0));
        }
    }
    let _restore = Restore(before);
    f()
}

/// Bullet's rate for a space made now on this thread ([`BULLET_RATE`],
/// [`with_bullet_settings`]).
pub fn bullet_rate() -> u32 {
    CHOSEN_BULLET.with(|c| c.get()).map_or_else(|| BULLET_RATE.load(Ordering::Relaxed), |(rate, _, _)| rate)
}

/// Whether a vehicle's joint made now on this thread lets its two bodies
/// collide, under either library: [`super::JOINED_COLLIDE`], the one
/// switch, unless [`with_bullet_settings`] chose for this thread. The
/// joints of parts (wheels, doors, blades) never collide with their piece,
/// as in the original.
pub fn joined_collide() -> bool {
    CHOSEN_BULLET.with(|c| c.get()).map_or_else(|| super::JOINED_COLLIDE.load(Ordering::Relaxed), |(_, collide, _)| collide)
}

/// Whether the ground of a space made now on this thread is oriented
/// under Bullet ([`BULLET_ORIENTED_GROUND`], [`with_bullet_settings`]).
pub fn bullet_oriented_ground() -> bool {
    CHOSEN_BULLET.with(|c| c.get()).map_or_else(|| BULLET_ORIENTED_GROUND.load(Ordering::Relaxed), |(_, _, oriented)| oriented)
}

/// Runs `f` with Bullet's rate, the collisions of joined bodies and the
/// ground's callback chosen for this thread alone.
pub fn with_bullet_settings<R>(rate: u32, joined_collide: bool, oriented_ground: bool, f: impl FnOnce() -> R) -> R {
    let before = CHOSEN_BULLET.with(|c| c.replace(Some((rate, joined_collide, oriented_ground))));
    struct Restore(Option<(u32, bool, bool)>);
    impl Drop for Restore {
        fn drop(&mut self) {
            CHOSEN_BULLET.with(|c| c.set(self.0));
        }
    }
    let _restore = Restore(before);
    f()
}

/// The library a space made now on this thread is stepped by.
pub fn backend() -> Backend {
    CHOSEN.with(|c| c.get()).unwrap_or_else(|| match BACKEND.load(Ordering::Relaxed) {
        1 => Backend::Bullet,
        0 => Backend::Rapier,
        _ => from_environment(),
    })
}

/// Chooses the library for the whole program.
pub fn set_backend(backend: Backend) {
    BACKEND.store(if backend == Backend::Bullet { 1 } else { 0 }, Ordering::Relaxed);
}

/// Runs `f` with spaces made on this thread stepped by `backend`; other
/// threads (tests running beside) are not touched.
pub fn with_backend<R>(backend: Backend, f: impl FnOnce() -> R) -> R {
    let before = CHOSEN.with(|c| c.replace(Some(backend)));
    struct Restore(Option<Backend>);
    impl Drop for Restore {
        fn drop(&mut self) {
            CHOSEN.with(|c| c.set(self.0));
        }
    }
    let _restore = Restore(before);
    f()
}
