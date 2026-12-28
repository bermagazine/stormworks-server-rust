//! The world's disasters on the server (`reference/notes/weather_waves.md`
//! 5): what the menu's requests 58 - 63 and the addons' `spawnTsunami`,
//! `spawnWhirlpool`, `cancelGerstner`, `spawnTornado`, `spawnMeteor` and
//! `spawnMeteorShower` do, and how the tornadoes and meteors then go on
//! each tick.
//!
//! The original's handlers mostly store nothing and tell every peer; the
//! state changes when the host's own hidden peer handles the event it was
//! sent, as every client does (`c2s_requests.md` 1.5). Here the event's
//! effect is applied at once to the server's copy:
//!
//! * 110 `spawn_rogue_wave` (`sub_1405F9300`): the sea's special wave is
//!   what the event says - here the handlers set it themselves.
//! * 111 `spawn_tornado` (`sub_1405F9BD0`): a tornado over the ground found
//!   by a ray from 3000 m down to 0 ([`crate::weather`], `sw_core::tornado`).
//! * 112 `despawn_tornado` (`sub_1405F9D10`): every tornado dies away.
//! * 113 `spawn_meteor` (`sub_1405F9D60`): a meteor on the world's list
//!   (`game+762112`), which the world tick flies a step a tick until it
//!   meets something or the sea (0x1404F5218..), then tells everybody 114.
//! * 114 `meteor_impact` (`sub_1405F9DF0`): an explosion as event 117's
//!   (`sub_1405FAC80`, `sw_core::explosion`: an impact of ammunition 14
//!   and a shock that pushes loose objects and characters); with its
//!   flag, in the sea, a tsunami where no larger special wave runs (and
//!   the addons' onTsunami).
//!
//! * the sky's clouds and lightning (`sw_core::clouds`): the clouds
//!   (`game+1816`, `sub_1401DD760`) drift each tick before the sky's tick
//!   `sub_1404EB4A0`, which with the `lightning` setting and rain above
//!   0.8 strikes from one of them now and then (event 120, and an EMP,
//!   event 116, on a vehicle above 120 m); request 67 `strike_lightning`
//!   zeroes its countdown.
//!
//! Not ported (UNVERIFIED in their effect here, see the note): what the
//! explosion's shell does to the forest and the world fires (neither is
//! in the rewrite), the tornado's debris
//! (only seen; their draws of `rand()` are made), what an eruption does (`session::nature`),
//! what a lightning strike does on a peer besides its flash (the call
//! `game+2136` vt+296 in `sub_1405FAE70`, not read), the scale map of the
//! waves (taken as 1).

use super::*;
use sw_core::tornado::{Tornado, Under};
use sw_core::waves::Kind;
use sw_script::addon::{translation, Arg, Matrix};

/// A meteor of the world's list (`game+762112`, 80-byte records).
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Meteor {
    pub(crate) pos: [f64; 3],
    /// Metres a tick.
    pub(crate) vel: [f64; 3],
    pub(crate) size: f32,
    /// Whether it raises a tsunami where it falls into the sea.
    pub(crate) tsunami: bool,
}

/// The CRT's `rand()` over 32767 (`(rand() & 0x7FFF) / 32767.0`).
fn rand01() -> f32 {
    sw_core::fish::crt_rand() as f32 / 32767.0
}

/// `sub_1400C7DF0`: a random float from `a` to `b`.
fn range(a: f32, b: f32) -> f32 {
    rand01() * (b - a) + a
}

fn f64_at(body: &[u8], at: usize) -> Option<f64> {
    Some(f64::from_le_bytes(body.get(at..at + 8)?.try_into().ok()?))
}

fn f32_at(body: &[u8], at: usize) -> Option<f32> {
    Some(f32::from_le_bytes(body.get(at..at + 4)?.try_into().ok()?))
}

fn place(body: &[u8]) -> Option<[f64; 3]> {
    Some([f64_at(body, 0)?, f64_at(body, 8)?, f64_at(body, 16)?])
}

/// What a tornado stands over: the physics' sea and ground.
struct Ground<'a>(Option<&'a crate::physics::Physics>);

impl Under for Ground<'_> {
    fn water(&self, at: [f64; 3]) -> f32 {
        self.0.map_or(0.0, |p| p.water_at(at))
    }

    fn ray(&self, from: [f64; 3], to: [f64; 3]) -> Option<(f64, bool)> {
        self.0?.closest_hit(from, to).map(|(point, ground)| (point[1], ground))
    }
}

/// The direction a meteor comes from (`sub_1405A5CD0`; the request's
/// `sub_1400C8900` / `sub_1400C8990` make the same): down at 18 to 36
/// degrees, from anywhere round. Two draws of `rand()`.
fn meteor_direction() -> [f32; 3] {
    let e = rand01() * 0.314_159_27 + 0.314_159_27;
    let (ce, se) = (e.cos(), e.sin());
    let y = ce * 0.0 - se;
    let h = se * 0.0 + ce;
    let a = rand01() * 6.283_185_5 - 3.141_592_7;
    let (ca, sa) = (a.cos(), a.sin());
    let d = [h * sa + ca * 0.0, y, h * ca - sa * 0.0];
    let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    if l > 0.0 {
        d.map(|v| v / l)
    } else {
        d
    }
}

/// Event 113's body: the place, the velocity in metres a tick, the size,
/// whether it raises a tsunami (`sub_1401543A0`).
fn meteor_event(pos: [f64; 3], vel: [f32; 3], size: f32, tsunami: bool) -> PoolItem {
    let mut body = Vec::with_capacity(41);
    pos.iter().for_each(|v| body.extend(v.to_le_bytes()));
    vel.iter().for_each(|v| body.extend(v.to_le_bytes()));
    body.extend(size.to_le_bytes());
    body.push(u8::from(tsunami));
    PoolItem { type_id: 113, body }
}

impl Sessions {
    /// The clouds, the flash of the last strike and the lightning, in the
    /// world step's order (`sub_1401DD760`, the flash at 0x1404F3E..,
    /// `sub_1404EB4A0`), at the scene's sample point (the waves' one, 2.1:
    /// the dedicated server's camera, never moved [I]). The sky's tick
    /// sets the clouds' wind and how many there are to be for the next
    /// tick from the same sample (`sub_1404EB200`: rain `+4`, the snow
    /// share `+8`: 1 in the winter event, else from the temperature
    /// `sub_1401D8090`). A strike tells every peer of it (event 120) after
    /// the EMP of a struck vehicle (event 116, `sub_140160EC0`), and the
    /// server's own peer takes both: the EMP on its copy, the flash
    /// (`sub_1405FAE70`).
    pub(super) fn sky_step(&mut self) {
        use sw_core::clouds::{self, EMP_INNER, EMP_OUTER, EMP_TICKS};
        let centre = sw_core::weather::WAVE_SAMPLE_POINT;
        let rate = self.clock_rate();
        self.clouds.step(rate, &self.sky.weather.tornadoes, centre);
        self.lightning.flash.step(sw_core::fish::crt_rand);
        let sample = self.sky.weather.sample(centre);
        let rain = sample.field[1];
        let settings = self.world.as_ref().and_then(World::settings);
        let winter = settings.as_ref().is_some_and(|s| s.event_flags & 2 != 0);
        let snow = if winter { 1.0 } else { self.sky.weather.addon_values(centre)[2] };
        self.clouds.wind = sample.flat;
        self.clouds.wanted = clouds::wanted(rain, &self.sky.weather.tornadoes);
        let enabled = settings.as_ref().is_some_and(|s| s.lightning);
        let vehicles: Vec<[f64; 3]> =
            self.world.as_ref().map(|w| w.spawned().iter().map(crate::sparse::place).collect()).unwrap_or_default();
        let Some(strike) = self.lightning.step(enabled, rain, snow, &self.clouds.list, centre, &vehicles) else { return };
        if let Some(at) = strike.emp {
            let emp = sw_proto::damage::SpawnEmp { position: at, ticks: EMP_TICKS, inner: EMP_INNER, outer: EMP_OUTER };
            self.tell_everyone_item(&emp.to_item());
            self.emp_own_copy(at, EMP_TICKS, EMP_INNER, EMP_OUTER);
        }
        let mut body = Vec::with_capacity(24);
        strike.at.iter().for_each(|v| body.extend(v.to_le_bytes()));
        self.tell_everyone_item(&PoolItem { type_id: 120, body });
        self.lightning.flash.strike();
        self.info(format!("lightning struck from ({:.0}, {:.0}, {:.0}){}", strike.at[0], strike.at[1], strike.at[2], if strike.emp.is_some() { " at a vehicle" } else { "" }));
    }

    /// Requests 58 - 63 of the menu (the dispatcher's cases 0x3A - 0x3F of
    /// `sub_140698FF0`). Each is for admins when the menu is locked
    /// (`settings_menu_lock`, `peer+162`), and refused silently else.
    pub(super) fn disaster_request(&mut self, index: usize, type_id: u32, body: &[u8]) {
        let allowed = self.peers[index].is_admin || !self.menu_locked;
        let label = self.peers[index].label();
        if !allowed {
            return;
        }
        match type_id {
            // spawn_rogue_wave / spawn_whirlpool: a place and a magnitude.
            58 | 60 => {
                let (Some(at), Some(magnitude)) = (place(body), f32_at(body, 24)) else { return self.unhandled(&label, type_id, body) };
                let kind = if type_id == 58 { Kind::Tsunami } else { Kind::Whirlpool };
                if self.request_special(kind, at, magnitude) {
                    self.info(format!("{label} started a {} at ({:.0}, {:.0}) of {magnitude}", if type_id == 58 { "tsunami" } else { "whirlpool" }, at[0], at[2]));
                }
            }
            // cancel_rogue_wave
            59 => self.cancel_special(),
            // spawn_tornado: a place. The addons first, then every peer.
            61 => {
                let Some(at) = place(body) else { return self.unhandled(&label, type_id, body) };
                self.addon_event("onTornado", vec![Arg::Matrix(translation(at))]);
                self.tornado_event(at);
                self.info(format!("{label} started a tornado at ({:.0}, {:.0})", at[0], at[2]));
            }
            // despawn_tornado
            62 => {
                self.tell_everyone_item(&PoolItem { type_id: 112, body: Vec::new() });
                for t in &mut self.sky.weather.tornadoes {
                    t.active = false;
                }
            }
            // spawn_meteor: a place and a magnitude; a shower of it.
            63 => {
                let (Some(at), Some(magnitude)) = (place(body), f32_at(body, 24)) else { return self.unhandled(&label, type_id, body) };
                self.meteor_shower(&translation(at), magnitude, true);
                self.info(format!("{label} called meteors down on ({:.0}, {:.0}), magnitude {magnitude}", at[0], at[2]));
            }
            _ => self.unhandled(&label, type_id, body),
        }
    }

    /// Request 58 / 60 (cases 0x3A / 0x3C): refused while a special wave
    /// runs that is at least as large (`sub_1401D1A50`); the magnitude is
    /// kept to 0 .. 1 (`sub_140708430`), and the addons hear of it with
    /// the kept one.
    fn request_special(&mut self, kind: Kind, at: [f64; 3], magnitude: f32) -> bool {
        let tick = self.physics.as_ref().map_or(0, crate::physics::Physics::sea_tick);
        let Some(special) = self.physics.as_mut().and_then(|p| p.special_mut()) else { return false };
        if !special.may_start(magnitude) {
            return false;
        }
        let kept = magnitude.max(0.0).min(1.0);
        special.set(kind, at[0] as f32, at[2] as f32, 0.0, kept, tick);
        let callback = if kind == Kind::Tsunami { "onTsunami" } else { "onWhirlpool" };
        self.addon_event(callback, vec![Arg::Matrix(translation(at)), Arg::Num(f64::from(kept))]);
        self.tell_special();
        true
    }

    /// `server.spawnTsunami` (`sub_1405A4F60`) and `server.spawnWhirlpool`
    /// (`sub_1405A5160`): refused east of 156 km; the magnitude kept to
    /// 0.03 .. 1. A whirlpool walks from the place in 500 m steps along z,
    /// away from the equator line z = 0 (along x where z is 0), up to 14
    /// times, to where the sea floor is below -50 m or the waves' scale
    /// above 0.275 and no larger special wave runs - so a wave that runs
    /// makes it walk on and fail. The addons hear of it with the matrix as
    /// it was given.
    pub(crate) fn spawn_special_wave(&mut self, whirlpool: bool, m: &Matrix, magnitude: f32) -> bool {
        let x = m[12];
        let km = (x * 0.001 + 0.5).floor();
        if (1000 * ((km * 1000.0 / 1000.0 + 0.5).floor() as i32)) as f32 > 156_000.0 {
            return false;
        }
        let tick = self.physics.as_ref().map_or(0, crate::physics::Physics::sea_tick);
        let Some(physics) = self.physics.as_ref() else { return false };
        let mut at = [m[12], m[13], m[14]];
        if whirlpool {
            let (dx, dy, dz) = (m[12] * 0.0, m[13] * 0.0 * 0.0, m[14]);
            let l = (dy * dy + dx * dx + dz * dz).sqrt();
            let step = if l <= 0.0 { [1.0, 0.0, 0.0] } else { [dx / l, dy / l, dz / l] };
            let mut tries = 0;
            loop {
                let floor = self.world.as_ref().and_then(|w| w.sea_floor_height_at(at[0], at[2])).unwrap_or(0.0);
                let deep = floor < -50.0 || physics.wave_scale(at) > 0.275_000_01;
                if deep && physics.special().is_some_and(|s| s.may_start(magnitude)) {
                    break;
                }
                tries += 1;
                at = [at[0] + step[0] * 500.0, at[1] + step[1] * 500.0, at[2] + step[2] * 500.0];
                if tries >= 15 {
                    return false;
                }
            }
        } else if !physics.special().is_some_and(|s| s.may_start(magnitude)) {
            return false;
        }
        let kept = if magnitude <= 0.029_999_999 {
            0.03
        } else if magnitude >= 1.0 {
            1.0
        } else {
            magnitude
        };
        let kind = if whirlpool { Kind::Whirlpool } else { Kind::Tsunami };
        if let Some(special) = self.physics.as_mut().and_then(|p| p.special_mut()) {
            special.set(kind, at[0] as f32, at[2] as f32, 0.0, kept, tick);
        }
        let callback = if whirlpool { "onWhirlpool" } else { "onTsunami" };
        self.addon_event(callback, vec![Arg::Matrix(*m), Arg::Num(f64::from(kept))]);
        self.tell_special();
        true
    }

    /// Request 59 (case 0x3B; `server.cancelGerstner` sends it from the
    /// host's own peer): a running special wave fades from now.
    pub(crate) fn cancel_special(&mut self) {
        let Some(special) = self.physics.as_mut().and_then(|p| p.special_mut()) else { return };
        if special.magnitude > 0.0 && special.phase != 2 {
            special.timer = 0;
            special.phase = 2;
            self.tell_special();
        }
    }

    /// Event 110 with the sea's special wave as it is, to everybody, and
    /// kept for who joins (`sub_1401608D0`, `sub_1401541E0`).
    fn tell_special(&mut self) {
        let Some(item) = self.special_event() else { return };
        self.tell_everyone_item(&item);
        if let Some(world) = &mut self.world {
            world.replace_recorded(item);
        }
    }

    fn special_event(&self) -> Option<PoolItem> {
        let s = self.physics.as_ref()?.special()?;
        let mut body = Vec::with_capacity(32);
        body.extend(s.x.to_le_bytes());
        body.extend(s.z.to_le_bytes());
        body.extend(s.timer.to_le_bytes());
        body.extend(s.phase.to_le_bytes());
        body.extend(s.magnitude.to_le_bytes());
        body.extend(s.maximum.to_le_bytes());
        body.extend(s.spawned.to_le_bytes());
        body.extend(u32::from(s.kind == Kind::Whirlpool).to_le_bytes());
        Some(PoolItem { type_id: 110, body })
    }

    /// Before the sea's tick (the world tick before `sub_1401D37D0`): the
    /// sea floor's height where the special wave is (`O+738272`,
    /// `sub_1404FA090`; where that is 0, `scale / 0.3 * -50`), which
    /// keeps a whirlpool to 0.009 of the depth; and the state kept for who
    /// joins, while one runs.
    pub(super) fn special_step(&mut self) {
        let Some(physics) = self.physics.as_ref() else { return };
        let Some(s) = physics.special() else { return };
        if s.magnitude == 0.0 && s.phase == 2 {
            return;
        }
        let at = [f64::from(s.x), 0.0, f64::from(s.z)];
        let mut depth = self.world.as_ref().and_then(|w| w.sea_floor_height_at(at[0], at[2])).unwrap_or(0.0);
        if depth == 0.0 {
            depth = (physics.wave_scale(at) / 0.300_000_01) * -50.0;
        }
        if let Some(s) = self.physics.as_mut().and_then(|p| p.special_mut()) {
            s.depth = depth;
        }
        if let (Some(item), Some(world)) = (self.special_event(), &mut self.world) {
            world.replace_recorded(item);
        }
    }

    /// Event 111 to everybody and the server's own copy of what it makes
    /// (`sub_1405F9BD0`): the ground under the place is the first hit, of
    /// those Bullet gives from 3000 m down to 0, that is not a vehicle's
    /// (its height, 0 when there is none); a tornado over it.
    fn tornado_event(&mut self, at: [f64; 3]) {
        let body: Vec<u8> = at.iter().flat_map(|v| v.to_le_bytes()).collect();
        self.tell_everyone_item(&PoolItem { type_id: 111, body });
        let ground = self.physics.as_ref().and_then(|p| p.hits([at[0], 3000.0, at[2]], [at[0], 0.0, at[2]]).into_iter().find(|(_, ground)| *ground)).map_or(0.0, |(point, _)| point[1]);
        self.sky.weather.tornadoes.push(Tornado::new([at[0], ground, at[2]]));
    }

    /// `server.spawnTornado` (`sub_1405A6690`): refused east of 156 km;
    /// every peer is told, then the addons.
    pub(crate) fn spawn_tornado(&mut self, m: &Matrix) -> bool {
        let km = (m[12] * 0.001 + 0.5).floor();
        if (1000 * ((km * 1000.0 / 1000.0 + 0.5).floor() as i32)) as f32 > 156_000.0 {
            return false;
        }
        self.tornado_event([m[12], m[13], m[14]]);
        self.addon_event("onTornado", vec![Arg::Matrix(*m)]);
        true
    }

    /// The tornadoes' tick (`sub_1401D71C0`, its loop): each is moved by
    /// the weather's wind at its top without storms, over the physics'
    /// sea and ground, and is let go once it died away; the damage rays
    /// they cast with `vehicle_damage` on (the server is the host) are
    /// request 99 from the host's own peer, handled here at once
    /// (UNVERIFIED: the original's go through its request queue, so a tick
    /// later).
    pub(super) fn tornado_step(&mut self, tick: u32) {
        if self.sky.weather.tornadoes.is_empty() {
            return;
        }
        let damage = self.world.as_ref().and_then(|w| w.settings()).is_some_and(|s| s.vehicle_damage);
        let mut storms = std::mem::take(&mut self.sky.weather.tornadoes);
        let mut rays = Vec::new();
        let ground = Ground(self.physics.as_ref());
        storms.retain_mut(|t| {
            let wind = self.sky.weather.sample_with(t.target, false).wind;
            let ray = t.step(wind, tick, &ground, damage, || {
                for _ in 0..5 {
                    sw_core::fish::crt_rand();
                }
            });
            rays.extend(ray);
            !t.gone()
        });
        self.sky.weather.tornadoes = storms;
        for ray in rays {
            self.damage_along(ray.from, ray.to, ray.amount);
        }
    }

    /// `server.spawnMeteor` (`sub_1405A5CD0`) - one meteor; the addons
    /// first - and `server.spawnMeteorShower` (`sub_1405A6030`), as the
    /// menu's request 63 (case 0x3F).
    pub(crate) fn spawn_meteor(&mut self, shower: bool, m: &Matrix, magnitude: f32, tsunami: bool) -> bool {
        if shower {
            self.meteor_shower(m, magnitude, tsunami);
            return true;
        }
        let d = meteor_direction();
        let start = [m[12] - f64::from(d[0] * 30_000.0), m[13] - f64::from(d[1] * 30_000.0), m[14] - f64::from(d[2] * 30_000.0)];
        let vel = d.map(|v| v * 20.0);
        let kept = if magnitude > 0.0 {
            if magnitude >= 1.0 {
                1.0
            } else {
                magnitude
            }
        } else {
            0.0
        };
        self.addon_event("onMeteor", vec![Arg::Matrix(*m), Arg::Num(f64::from(magnitude))]);
        self.meteor_to_everyone(start, vel, 1.0f32.max(kept * 20.0), tsunami);
        true
    }

    /// A meteor of 30 km off, with `(int)(magnitude * 10)` smaller ones
    /// round it that each peer draws its own size and speed of. The
    /// request tells the addons before the smaller ones and passes them a
    /// translation; `spawnMeteorShower` the same. UNVERIFIED: the server's
    /// own copy is taken as the first of the peers drawn for (its hidden
    /// peer joined first).
    fn meteor_shower(&mut self, m: &Matrix, magnitude: f32, tsunami: bool) {
        let d = meteor_direction();
        let target = [m[12], m[13], m[14]];
        let start = [target[0] - f64::from(d[0] * 30_000.0), target[1] - f64::from(d[1] * 30_000.0), target[2] - f64::from(d[2] * 30_000.0)];
        let kept = magnitude.max(0.0).min(1.0);
        self.meteor_to_everyone(start, d.map(|v| v * 20.0), 1.0f32.max(kept * 20.0), tsunami);
        self.addon_event("onMeteor", vec![Arg::Matrix(translation(target)), Arg::Num(f64::from(magnitude))]);
        let spread = f64::from(kept * 500.0);
        for _ in 0..((kept * 10.0) as i32) {
            let z = range(-1.0, 1.0);
            let x = range(-1.0, 1.0);
            let off = [f64::from(x) * spread, 0.0 * spread, f64::from(z) * spread];
            let far = range(20_000.0, kept * 15_000.0 + 20_000.0);
            let back = d.map(|v| f64::from(v * far));
            let at = [target[0] + off[0] - back[0], target[1] + off[1] - back[1], target[2] + off[2] - back[2]];
            let draw = || {
                let size = 1.0f32.max(range(0.1, 0.400_000_01) * (kept * 20.0));
                let speed = range(19.0, 20.0);
                (size, d.map(|v| v * speed))
            };
            let (size, vel) = draw();
            self.meteors.push(Meteor { pos: at, vel: vel.map(f64::from), size, tsunami: false });
            for p in self.peers.iter_mut().filter(|p| p.state == PeerState::Loaded && p.update_at.is_some()) {
                let (size, vel) = draw();
                p.events.push(meteor_event(at, vel, size, false));
            }
        }
    }

    /// Event 113 of one meteor to everybody, and the server's own copy.
    fn meteor_to_everyone(&mut self, pos: [f64; 3], vel: [f32; 3], size: f32, tsunami: bool) {
        self.tell_everyone_item(&meteor_event(pos, vel, size, tsunami));
        self.meteors.push(Meteor { pos, vel: vel.map(f64::from), size, tsunami });
    }

    /// The meteors' tick (the world tick, 0x1404F5218..0x1404F5853): one
    /// that meets anything on its next step (`sub_1400F4A50`, group 127,
    /// mask 255), or is under the water where it is, falls there -
    /// everybody is told (event 114: the place, the size, the flag), the
    /// server's copy takes it (`sub_1405F9DF0`); the others fly on.
    pub(super) fn meteor_step(&mut self) {
        if self.meteors.is_empty() {
            return;
        }
        let mut fallen = Vec::new();
        let physics = self.physics.as_ref();
        self.meteors.retain_mut(|m| {
            let to = [m.pos[0] + m.vel[0], m.pos[1] + m.vel[1], m.pos[2] + m.vel[2]];
            let met = physics.and_then(|p| p.closest_hit(m.pos, to)).is_some();
            let under = physics.map_or(0.0, |p| p.water_at(m.pos));
            if met || f64::from(under) > m.pos[1] {
                fallen.push(m.clone());
                return false;
            }
            m.pos = to;
            true
        });
        for m in fallen {
            let mut body: Vec<u8> = m.pos.iter().flat_map(|v| v.to_le_bytes()).collect();
            body.extend(m.size.to_le_bytes());
            body.push(u8::from(m.tsunami));
            self.tell_everyone_item(&PoolItem { type_id: 114, body });
            self.meteor_impact(m.pos, m.size, m.tsunami);
        }
    }

    /// Event 114 on the server's own peer (`sub_1405F9DF0`). First an
    /// explosion as event 117's (`sub_1405FAC80`, size 1.0) of the
    /// meteor's size, three times that with the flag (0x1405F9E3E) - its
    /// record's impact damages what is near. With its flag,
    /// where the water stands higher than 3 m under it, the waves' scale
    /// there is above 0.13 and no special wave of half a magnitude or more
    /// runs: a tsunami of 0.5 rising to the scale, begun 30 ticks ago, of
    /// which the addons hear (onTsunami, 0.5). Not sent again: every peer
    /// makes the same of the same event.
    fn meteor_impact(&mut self, at: [f64; 3], size: f32, tsunami: bool) {
        self.explode(at, if tsunami { size * 3.0 } else { size }, 1.0);
        if !tsunami {
            return;
        }
        let Some(physics) = self.physics.as_ref() else { return };
        if !(f64::from(physics.water_at(at) + 3.0) > at[1]) {
            return;
        }
        let scale = physics.wave_scale(at);
        let tick = physics.sea_tick();
        let free = physics.special().is_some_and(|s| (s.magnitude == 0.0 && s.phase == 2) || s.maximum < 0.5);
        if !(scale > 0.13 && free) {
            return;
        }
        self.addon_event("onTsunami", vec![Arg::Matrix(translation(at)), Arg::Num(0.5)]);
        if let Some(special) = self.physics.as_mut().and_then(|p| p.special_mut()) {
            special.set(Kind::Tsunami, at[0] as f32, at[2] as f32, 0.5, scale, tick.wrapping_sub(30));
        }
        if let (Some(item), Some(world)) = (self.special_event(), &mut self.world) {
            world.replace_recorded(item);
        }
    }
}
