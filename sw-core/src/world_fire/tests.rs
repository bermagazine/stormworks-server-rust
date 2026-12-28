use std::cell::Cell;

use super::*;

fn dry(_: [f64; 3]) -> f64 {
    -1000.0
}

fn object(id: i32, lit: bool, magnitude: f32) -> FireObject {
    FireObject {
        id,
        position: [0.0; 3],
        size: 1.0,
        magnitude,
        lit,
        explosive: false,
        detonated: false,
        parent: 0,
        local: IDENTITY,
        ignition: 0.5,
        explosion: 1.0,
    }
}

/// Ticks, and how many `rand()` each drew.
fn run(fires: &mut WorldFires, sea: &dyn Fn([f64; 3]) -> f64, n: usize) -> (Vec<u32>, Vec<Detonation>) {
    let drawn = Cell::new(0u32);
    let mut rand = || {
        drawn.set(drawn.get() + 1);
        0
    };
    let mut per_tick = Vec::new();
    let mut out = Vec::new();
    for _ in 0..n {
        let before = drawn.get();
        out.extend(fires.tick(sea, &mut rand));
        per_tick.push(drawn.get() - before);
    }
    (per_tick, out)
}

/// `sub_140441F10`: a lit fire starts at 0.20005 at least and warm, an
/// unlit one at 0 and cold.
#[test]
fn an_object_lights_its_record_as_it_says() {
    let lit = Fire::of_object(&object(7, true, 0.0));
    assert_eq!((lit.magnitude, lit.warmth, lit.lit, lit.object), (0.200_05, 1.0, true, 7));
    assert_eq!(Fire::of_object(&object(7, true, 0.7)).magnitude, 0.7);
    let unlit = Fire::of_object(&object(8, false, 0.7));
    assert_eq!((unlit.magnitude, unlit.warmth, unlit.lit), (0.0, 0.0, false));
    assert!(lit.burns() && !unlit.burns());
}

/// A fire above 0.2 grows by 0.0001 a tick; its particles draw nine
/// `rand()` each, one for every 30 of its emitter's store, which takes
/// 5 m a tick: the first after 30 ticks at 0.2.
#[test]
fn a_burning_fire_grows_and_draws_for_its_particles() {
    let mut fires = WorldFires::default();
    fires.fires.push(Fire::of_object(&object(1, true, 0.0)));
    let (per_tick, out) = run(&mut fires, &dry, 31);
    assert!(out.is_empty());
    assert!(per_tick[..29].iter().all(|n| *n == 0), "{per_tick:?}");
    assert_eq!(per_tick[29], 9);
    assert!((fires.fires[0].magnitude - (0.200_05 + 31.0 * 0.000_1)).abs() < 1e-5);
    // Unlit, nothing burns, nothing is drawn; alone it stays at 0.
    let mut cold = WorldFires::default();
    cold.fires.push(Fire::of_object(&object(2, false, 0.0)));
    let (per_tick, _) = run(&mut cold, &dry, 100);
    assert!(per_tick.iter().all(|n| *n == 0));
    assert_eq!(cold.fires[0].magnitude, 0.0);
}

/// A cold fire near one that burns above 0.2 warms by 0.0005 a tick and
/// is lit when warm through, then grows; far off it does not.
#[test]
fn a_fire_catches_from_a_burning_one_near_it() {
    let mut fires = WorldFires::default();
    let mut burning = Fire::of_object(&object(1, true, 0.5));
    burning.shows = false;
    let mut cold = Fire::of_object(&object(2, false, 0.0));
    cold.shows = false;
    // Within (1 * 0.5 + 1)^2 = 2.25 m^2 of it.
    cold.position = [1.4, 0.0, 0.0];
    cold.warmth = 0.998_6;
    fires.fires = vec![burning, cold];
    run(&mut fires, &dry, 2);
    assert!(!fires.fires[1].lit && fires.fires[1].magnitude == 0.0);
    run(&mut fires, &dry, 1);
    assert!(fires.fires[1].lit);
    assert!((fires.fires[1].magnitude - 0.000_1).abs() < 1e-7);
    // Out of reach: it cools back to 0.
    fires.fires[1].position = [1.6, 0.0, 0.0];
    run(&mut fires, &dry, 3);
    assert_eq!(fires.fires[1].magnitude, 0.0);
}

/// Every 61st tick the sea above a fire takes 0.1 off it.
#[test]
fn the_sea_puts_a_fire_down_every_61st_tick() {
    let mut fires = WorldFires::default();
    let mut f = Fire::of_object(&object(1, true, 0.9));
    f.shows = false;
    fires.fires.push(f);
    let wet = |_: [f64; 3]| 1.0;
    run(&mut fires, &wet, 60);
    assert!((fires.fires[0].magnitude - (0.9 + 60.0 * 0.000_1)).abs() < 1e-5);
    run(&mut fires, &wet, 1);
    assert!((fires.fires[0].magnitude - (0.9 + 61.0 * 0.000_1 - 0.1)).abs() < 1e-5);
}

/// An explosive fire smokes within 0.1 of its ignition point and goes off
/// at it, once, with its explosion's magnitude.
#[test]
fn an_explosive_fire_goes_off_at_its_ignition_point() {
    let mut fires = WorldFires::default();
    let mut f = Fire::of_object(&FireObject { explosive: true, ignition: 0.4, explosion: 3.0, ..object(1, true, 0.399_95) });
    f.shows = false;
    fires.fires.push(f);
    let (per_tick, out) = run(&mut fires, &dry, 1);
    assert_eq!(out, [Detonation { position: [0.0; 3], magnitude: 3.0 }]);
    assert!(fires.fires[0].detonated);
    // The smoke's store takes 0.12 a tick: nothing yet.
    assert_eq!(per_tick, [0]);
    assert!(run(&mut fires, &dry, 10).1.is_empty());
    // Smoke for nine ticks below the point: one particle, ten draws.
    let mut g = WorldFires::default();
    let mut f = Fire::of_object(&FireObject { explosive: true, ignition: 0.9, ..object(1, true, 0.85) });
    f.shows = false;
    g.fires.push(f);
    let (per_tick, out) = run(&mut g, &dry, 9);
    assert!(out.is_empty());
    assert_eq!(per_tick.iter().sum::<u32>(), 10);
    assert_eq!(per_tick[8], 10);
}

/// The chaff clouds: three `rand()` each a tick, gone when their strength
/// runs out.
#[test]
fn chaff_draws_three_a_tick_until_it_is_spent() {
    let mut fires = WorldFires::default();
    fires.chaff = vec![Chaff { position: [0.0; 3], left: 2.0 }, Chaff { position: [1.0; 3], left: 1.0 }];
    let (per_tick, _) = run(&mut fires, &dry, 3);
    assert_eq!(per_tick, [6, 3, 0]);
    assert!(fires.chaff.is_empty());
}

/// A launcher's cloud lasts 360 ticks: still there after 359, gone at the
/// 360th.
#[test]
fn a_cloud_of_chaff_lasts_six_seconds() {
    let mut fires = WorldFires::default();
    fires.chaff = vec![Chaff { position: [0.0; 3], left: CHAFF_STRENGTH }];
    run(&mut fires, &dry, 359);
    assert_eq!(fires.chaff.len(), 1);
    assert_eq!(fires.chaff[0].left, 1.0);
    run(&mut fires, &dry, 1);
    assert!(fires.chaff.is_empty());
}

/// The world step after the tick (`sub_140547AD0`): a lit fire that lost
/// more than 0.01 to the drops is told, one without magnitude is out,
/// also when it only died down; an unlit one is not looked at.
#[test]
fn what_the_drops_do_to_a_fire_is_told() {
    let mut fires = WorldFires::default();
    for (id, lit, magnitude) in [(1, true, 0.5), (2, true, 0.5), (3, true, 0.0), (4, false, 0.0), (5, true, 0.3)] {
        let mut f = Fire::of_object(&object(id, lit, magnitude));
        f.magnitude = magnitude;
        fires.fires.push(f);
    }
    let mut seen = Vec::new();
    let told = fires.douse(&mut |f| {
        seen.push(f.object);
        f.magnitude -= match f.object {
            1 => 0.25,
            2 => 0.005,
            5 => 0.3,
            _ => 0.0,
        };
    });
    assert_eq!(seen, [1, 2, 3, 5]);
    assert_eq!(
        told,
        [
            Told { object: 1, magnitude: 0.25, lit: true },
            Told { object: 3, magnitude: 0.0, lit: false },
            Told { object: 5, magnitude: 0.0, lit: false },
        ]
    );
    assert!(fires.of_object(1).unwrap().lit && !fires.of_object(3).unwrap().lit);
    assert!(fires.douse(&mut |_| {}).is_empty());
}
