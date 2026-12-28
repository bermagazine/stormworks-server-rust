use super::*;

fn dry(_: [f64; 3], _: [f64; 3]) -> Option<Met<u32>> {
    None
}

fn fire(size: f32) -> Fire {
    let mut f = Fire::default();
    (f.size, f.magnitude, f.position) = (size, 0.5, [0.0, 1.0, 10.0]);
    f.set_lit(true);
    f
}

/// The first drop is let go at its second emission, each other when the
/// mouth is more than 3 m past it.
#[test]
fn a_mouth_lets_a_drop_go_every_three_metres() {
    let mut s = Sprays::default();
    let mut drawn = 0;
    let mut rand = || {
        drawn += 1;
        0
    };
    s.emit(7, [0.0; 3], [2.0, 0.0, 0.0], &mut rand);
    assert_eq!(s.streams[0].drops[0].state, State::Held);
    s.emit(7, [0.0; 3], [2.0, 0.0, 0.0], &mut rand);
    assert_eq!(s.streams[0].drops[0].state, State::Flying);
    assert_eq!(s.streams[0].drops[0].velocity, [1.0, 0.0, 0.0]);
    // It flies a metre a tick: 1, 2, 3 are near, 4 is far enough.
    for _ in 0..3 {
        s.tick(true, &mut dry, &mut Vec::new());
        s.emit(7, [0.0; 3], [2.0, 0.0, 0.0], &mut rand);
        assert_eq!(s.drops(), 2);
        assert_eq!(s.streams[0].drops[1].state, State::Held);
    }
    s.tick(true, &mut dry, &mut Vec::new());
    s.emit(7, [0.0; 3], [2.0, 0.0, 0.0], &mut rand);
    assert_eq!(s.streams[0].drops[1].state, State::Flying);
    assert_eq!(drawn, 4, "two rand() a drop");
}

/// A drop falls above y = 0, is gone after 300 ticks, and the held one a
/// stopped mouth leaves stays.
#[test]
fn drops_fall_age_and_leave_one_behind() {
    let mut s = Sprays::default();
    for _ in 0..2 {
        s.emit(1, [0.0, 5.0, 0.0], [0.2, 0.0, 0.0], &mut || 0);
    }
    s.tick(true, &mut dry, &mut Vec::new());
    let d = s.streams[0].drops[0];
    assert_eq!(d.at, [f64::from(0.1f32), 5.0, 0.0]);
    assert_eq!(d.velocity[1], -FALL);
    s.emit(1, [0.0, 5.0, 0.0], [0.2, 0.0, 0.0], &mut || 0);
    s.stop(&|_| false);
    for _ in 0..LIFE {
        s.tick(true, &mut dry, &mut Vec::new());
    }
    assert_eq!((s.moves(), s.is_empty()), (false, false));
    assert_eq!(s.places().collect::<Vec<_>>(), [[0.0, 5.0, 0.0]]);
}

/// What a ray meets stops the drop four ticks ahead, is reported once,
/// and the drop goes 38 ticks later.
#[test]
fn a_drop_that_meets_something_reports_it() {
    let mut s = Sprays::default();
    for _ in 0..2 {
        s.emit(1, [0.0; 3], [1.0, 0.0, 0.0], &mut || 0);
    }
    s.stop(&|_| false);
    let mut hits = Vec::new();
    let mut wall = |from: [f64; 3], to: [f64; 3]| (from[0] < 5.0 && to[0] >= 5.0).then(|| Met { at: [5.0, 0.0, 0.0], on: Some(9u32) });
    let mut ticks = 0;
    while s.moves() {
        s.tick(true, &mut wall, &mut hits);
        ticks += 1;
        assert!(ticks < 100);
    }
    assert_eq!(hits, [9]);
    // Six ticks of flight, the seventh meets the wall with 293 left.
    assert_eq!(ticks, 7 + 37 + 1);
}

/// While nothing burns no ray is cast; when something does, a drop that
/// went through a wall meanwhile was stopped by it then, and that is not
/// told.
#[test]
fn rays_are_cast_only_near_a_fire() {
    let mut s = Sprays::default();
    for _ in 0..2 {
        s.emit(1, [0.0; 3], [1.0, 0.0, 0.0], &mut || 0);
    }
    let mut hits: Vec<u32> = Vec::new();
    for _ in 0..20 {
        s.tick(false, &mut |_, _| panic!("a ray"), &mut hits);
    }
    let mut wall = |from: [f64; 3], to: [f64; 3]| (from[0] < 5.0 && to[0] >= 5.0).then(|| Met { at: [5.0, 0.0, 0.0], on: Some(9u32) });
    s.tick(true, &mut wall, &mut hits);
    assert!(hits.is_empty());
    assert_eq!(s.streams[0].drops[0].at, [5.0, 0.0, 0.0]);
    assert_eq!(s.streams[0].drops[0].state, State::Landed);
    // The seventh tick met the wall, 14 more took 8 each.
    assert_eq!(s.streams[0].drops[0].life, LIFE - 7 - 14 * LANDED);
}

/// Drops thrown up over flat ground, at a wall and past it: those that flew
/// without rays are, once something burns, where and as old as those that
/// looked all the time.
#[test]
fn drops_that_flew_blind_are_where_the_others_are() {
    let mut ground = |from: [f64; 3], to: [f64; 3]| {
        let crossed = |k: usize, at: f64| (from[k] - at) * (to[k] - at) <= 0.0;
        (crossed(1, 0.3) || (crossed(2, 60.0) && from[1].min(to[1]) < 8.0)).then_some(Met { at: to, on: Some(0u32) })
    };
    let (mut looked, mut blind) = (Sprays::default(), Sprays::default());
    let mut told = Vec::new();
    for tick in 0..400 {
        let (angle, side) = (0.2 + 0.002 * tick as f32, 0.001 * tick as f32);
        let velocity = [side, 2.6 * angle.sin(), 2.6 * angle.cos()];
        for s in [&mut looked, &mut blind] {
            s.emit(1, [0.0, 1.0, 0.0], velocity, &mut || 0);
        }
        looked.tick(true, &mut ground, &mut told);
        blind.tick(false, &mut |_, _| panic!("a ray"), &mut told);
    }
    assert!(told.len() > 50);
    assert!(blind.drops() > looked.drops());
    told.clear();
    looked.tick(true, &mut ground, &mut told);
    let now = std::mem::take(&mut told);
    blind.tick(true, &mut ground, &mut told);
    assert_eq!(told, now, "only what lands now");
    assert_eq!(blind.streams, looked.streams);
}

/// The drops of an oil rig's blowout ask for no rays (v1.15.33
/// `sub_1403B6400`, `+25` of the stream 0).
#[test]
fn a_gush_goes_through_everything() {
    let mut s = Sprays::default();
    for _ in 0..2 {
        s.gush(1, [0.0; 3], [1.0, 0.0, 0.0], &mut || 0);
    }
    for _ in 0..20 {
        s.tick(true, &mut |_, _| -> Option<Met<u32>> { panic!("a ray") }, &mut Vec::new());
    }
    assert_eq!((s.streams[0].drops[0].state, s.streams[0].drops[0].at), (State::Flying, [10.0, 0.0, 0.0]));
}

/// The trees of a cell are looked at when the box of all the system's
/// drops, a metre wider, meets theirs - used drops count for it, and those
/// left behind (v1.15.33 `sub_140269D30`, `sub_1404BC730`).
#[test]
fn drops_beside_the_trees_reach_them_through_their_box() {
    // One tree: its cell's box is no wider than its foot, and 10 m high.
    let burning = || {
        let mut f = Forest::default();
        f.plant((0, 0), &[crate::forest::Tree { at: [100.0, 20.0, 5.0], size: 1.0 }]);
        f.light_at([100.0, 20.0, 5.0], 1.0);
        f
    };
    let held = |s: &mut Sprays, mouth, x| s.emit(mouth, [x, 20.0, 5.0], [0.0; 3], &mut || 0);
    let takes = |s: &mut Sprays| {
        let mut f = burning();
        s.tick(true, &mut dry, &mut Vec::new());
        s.douse_trees(&mut f);
        let out = f.burning().all(|c| c.alight.is_empty());
        out
    };
    let mut s = Sprays::default();
    held(&mut s, 1, 100.9);
    assert!(takes(&mut s));
    let mut s = Sprays::default();
    held(&mut s, 1, 101.5);
    assert!(!takes(&mut s));
    // Another drop on the other side, too far to take from it itself.
    held(&mut s, 2, 95.0);
    assert!(takes(&mut s));
    assert!(!takes(&mut s), "the near one is used");
    // Used and left behind it counts on.
    let mut s = Sprays::default();
    held(&mut s, 1, 100.9);
    assert!(takes(&mut s));
    s.stop(&|_| false);
    assert!(!takes(&mut s));
    held(&mut s, 2, 101.5);
    assert!(takes(&mut s));
}

/// A drop takes 0.06 a size off a fire within 3 m, once.
#[test]
fn a_drop_takes_from_a_fire_once() {
    let mut s = Sprays::default();
    s.emit(1, [0.0, 1.0, 7.1], [0.0; 3], &mut || 0);
    let mut f = fire(2.0);
    assert!(!s.douse(&mut f));
    assert_eq!(f.magnitude, 0.5 - DOUSE / 2.0);
    assert_eq!(f.warmth, 0.0);
    assert!(!s.douse(&mut f));
    assert_eq!(f.magnitude, 0.5 - DOUSE / 2.0);
    // Held at the mouth it is a new drop every tick.
    s.emit(1, [0.0, 1.0, 7.1], [0.0; 3], &mut || 0);
    s.douse(&mut f);
    assert_eq!(f.magnitude, 0.5 - DOUSE / 2.0 - DOUSE / 2.0);
    // Three metres is too far, but not from a big fire.
    let mut far = Sprays::default();
    far.emit(1, [0.0, 1.0, 7.0], [0.0; 3], &mut || 0);
    let mut f = fire(1.0);
    far.douse(&mut f);
    assert_eq!(f.magnitude, 0.5);
    let mut f = fire(5.0);
    far.douse(&mut f);
    assert!(f.magnitude < 0.5);
}

/// A mouth that stopped leaves a drop that still takes from a fire that
/// comes near, once.
#[test]
fn a_drop_left_behind_works_once() {
    let mut s = Sprays::default();
    s.emit(1, [0.0, 1.0, 10.0], [0.0; 3], &mut || 0);
    s.stop(&|_| false);
    s.tick(false, &mut dry, &mut Vec::new());
    assert!(!s.moves() && !s.is_empty());
    let mut f = fire(1.0);
    f.magnitude = 0.05;
    assert!(s.douse(&mut f), "the last of it");
    assert_eq!(f.magnitude, 0.0);
    assert_eq!(s.places().count(), 0);
    f.magnitude = 0.05;
    assert!(!s.douse(&mut f) && f.magnitude == 0.05);
}

fn level() -> BodyFrame {
    BodyFrame::new([100.0, 10.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1000.0)
}

fn barrel(mirror: u8) -> Barrel {
    Barrel { mount: Mount::new([4, 0, 0], [1, 0, 0, 0, 1, 0, 0, 0, 1], mirror, [0.0; 3]), pivot: [0.0; 3] }
}

fn close(a: [f32; 3], b: [f32; 3]) -> bool {
    (0..3).all(|i| (a[i] - b[i]).abs() < 1e-5)
}

/// A nozzle throws along its y from its own cell; how hard goes with the
/// root of the liquid, up to 0.02 a tick.
#[test]
fn a_nozzle_throws_along_its_y() {
    assert!(barrel(0).spray(0, 0, &level(), [0.0; 2], false, LEAST).is_none());
    let s = barrel(0).spray(0, 3, &level(), [0.0; 2], false, 0.5).unwrap();
    assert_eq!((s.component, s.at), (3, [101.0, 10.0, 0.0]));
    let v = s.velocity(&mut || panic!("no draw"));
    assert!(close(v, [0.0, 0.019f32.sqrt() * 20.0, 0.0]), "{v:?}");
    let v = barrel(2).spray(0, 0, &level(), [0.0; 2], false, 0.005).unwrap().velocity(&mut || 0);
    assert!(close(v, [0.0, -(0.004f32.sqrt()) * 20.0, 0.0]), "{v:?}");
    // Wide open: half as hard, and to the side by two draws.
    let wide = barrel(0).spray(0, 0, &level(), [1.0, 0.0], false, 0.5).unwrap();
    let k = 0.019f32.sqrt() * 10.0;
    let mut draws = [0, 0x7FFF].into_iter();
    let v = wide.velocity(&mut || draws.next().unwrap());
    assert!(close(v, [0.5 * k, k, -0.5 * k]), "{v:?}");
}

/// A cannon throws along its z, turned by its pivot and pitch, from 0.2 m
/// before the point half a metre over its pivot.
#[test]
fn a_cannon_turns_with_its_inputs() {
    let k = 0.019f32.sqrt() * 20.0;
    let throw = |rotation: [f32; 2]| {
        let s = barrel(0).spray(0, 0, &level(), rotation, true, 1.0).unwrap();
        (s.at.map(|v| v as f32), s.velocity(&mut || panic!("no draw")))
    };
    let quarter = std::f32::consts::FRAC_PI_2;
    let (at, v) = throw([0.0, 0.0]);
    assert!(close(at, [101.0, 10.5, 0.2]) && close(v, [0.0, 0.0, k]), "{at:?} {v:?}");
    let (at, v) = throw([quarter, 0.0]);
    assert!(close(at, [101.2, 10.5, 0.0]) && close(v, [k, 0.0, 0.0]), "{at:?} {v:?}");
    let (at, v) = throw([0.0, -quarter]);
    assert!(close(at, [101.0, 10.7, 0.0]) && close(v, [0.0, k, 0.0]), "{at:?} {v:?}");
}
