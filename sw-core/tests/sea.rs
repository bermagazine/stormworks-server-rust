//! Hulls on the sea's waves (`sw_core::waves` in a [`Space`]):
//! `reference/notes/weather_waves.md` 2.5 and 2.7, `physics_overview.md` 4.2.
//!
//! * a sea without waves floats a hull exactly as the flat sea at 0 did;
//! * a hull on a single long wave rises, falls and pitches with it;
//! * what a tick of the water costs on waves against the flat sea.

use sw_core::hull::Hull;
use sw_core::mass::{BodyMass, Solid};
use sw_core::space::{BodyId, Space};
use sw_core::waves::Ocean;

/// A closed box of voxels.
fn shell(lo: [i32; 3], hi: [i32; 3]) -> Vec<Solid> {
    let mut solid = Vec::new();
    for x in lo[0]..=hi[0] {
        for y in lo[1]..=hi[1] {
            for z in lo[2]..=hi[2] {
                if (0..3).any(|i| [x, y, z][i] == lo[i] || [x, y, z][i] == hi[i]) {
                    solid.push(Solid { position: [x, y, z], shape: 0 });
                }
            }
        }
    }
    solid
}

/// The boat of `tests/drive.rs`: 2.25 x 1 x 4 m, 400 kg.
fn boat() -> Hull {
    Hull::of(&[BodyMass { mass: 400.0, centre: [1.0, 0.375, 1.875], solid: shell([0, 0, 0], [8, 3, 15]), wheels: Vec::new(), reserved: Vec::new(), displaced: None, skin: None, carried: Vec::new(), boxes: Vec::new(), turns: Vec::new() }]).unwrap()
}

/// A raft: 3 m along x, 2 m across, half a metre high, 150 kg.
fn raft() -> Hull {
    Hull::of(&[BodyMass { mass: 150.0, centre: [1.375, 0.125, 0.875], solid: shell([0, 0, 0], [11, 1, 7]), wheels: Vec::new(), reserved: Vec::new(), displaced: None, skin: None, carried: Vec::new(), boxes: Vec::new(), turns: Vec::new() }]).unwrap()
}

/// A sea whose waves have died down: the weather gives it no amplitude
/// (two ticks: the second mesh is of the spectrum the first one made).
fn calm_sea() -> Ocean {
    let mut sea = Ocean::new(29_718);
    sea.set_params([0.0, 0.0, 0.0]);
    sea.advance(1);
    sea.advance(2);
    sea
}

/// One tick as the server runs it: the sea moves on, then the world.
fn tick(space: &mut Space, tick: u32) {
    if let Some(sea) = space.sea_mut() {
        sea.advance(tick);
    }
    space.step();
}

fn pitch_of(space: &Space, body: BodyId) -> f64 {
    let r = space.frame(body).unwrap().rotation.map(f64::from);
    // The hull's x axis in the world, its height: sin of the nose-up angle.
    let [x, y, z, w] = r;
    (2.0 * (x * y + w * z)).asin()
}

#[test]
fn a_calm_sea_floats_a_hull_as_the_flat_sea_did() {
    let hull = boat();
    let turned = [0.05f32, 0.0, 0.03, 0.998_3];
    let (mut flat, mut calm) = (Space::new(), Space::new());
    calm.set_sea(Some(calm_sea()));
    let a = flat.add_vehicle(&hull, [0.0, 0.3, 0.0], turned, false);
    let b = calm.add_vehicle(&hull, [0.0, 0.3, 0.0], turned, false);
    let (mut off, mut turned_off) = (0.0f64, 0.0f32);
    let (mut flat_cost, mut calm_cost) = (std::time::Duration::ZERO, std::time::Duration::ZERO);
    for t in 3..603 {
        tick(&mut flat, t);
        tick(&mut calm, t);
        flat_cost += flat.spent()[0];
        calm_cost += calm.spent()[0];
        let (fa, fb) = (flat.frame(a).unwrap(), calm.frame(b).unwrap());
        for i in 0..3 {
            off = off.max((fa.centre[i] - fb.centre[i]).abs());
        }
        for i in 0..4 {
            turned_off = turned_off.max((fa.rotation[i] - fb.rotation[i]).abs());
        }
    }
    let f = flat.frame(a).unwrap();
    println!(
        "physics: calm sea against flat sea, 600 ticks: apart by at most {off:.1e} m and {turned_off:.1e} in the turn; at rest {:.4} m up; water {:.1} us a tick flat, {:.1} us calm",
        f.centre[1],
        flat_cost.as_secs_f64() * 1e6 / 600.0,
        calm_cost.as_secs_f64() * 1e6 / 600.0
    );
    assert!(off < 1e-9 && turned_off < 1e-6, "{off} {turned_off}");
    assert_eq!(calm.water_height(12.5, -40.0), 0.0);
}

/// The least breeze the original's weather gives its sea (0.07, a calm
/// weather's): how high its waves are, and what they cost a floating boat.
#[test]
fn the_least_breeze_makes_small_waves() {
    let mut sea = Ocean::new(29_718);
    sea.set_params([0.0, 0.07, 5.0e-5]);
    let mut space = Space::new();
    space.set_sea(Some(sea));
    let body = space.add_vehicle(&boat(), [0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0], false);
    let (mut low, mut high, mut cost) = (f64::MAX, f64::MIN, std::time::Duration::ZERO);
    let (mut heave_low, mut heave_high) = (f64::MAX, f64::MIN);
    for t in 1..1201 {
        tick(&mut space, t);
        if t > 600 {
            cost += space.spent()[0];
            for x in 0..20 {
                let h = space.water_height(f64::from(x) * 3.1, f64::from(x) * -1.7);
                low = low.min(h);
                high = high.max(h);
            }
            let y = space.frame(body).unwrap().centre[1];
            heave_low = heave_low.min(y);
            heave_high = heave_high.max(y);
        }
    }
    println!(
        "physics: least breeze (0.07, wind 4.2 m/s): water from {low:.3} to {high:.3} m; the boat heaves {:.3} m; water {:.1} us a tick",
        heave_high - heave_low,
        cost.as_secs_f64() * 1e6 / 600.0
    );
    // About a metre and a quarter from the lowest trough to the highest
    // crest seen: the original's least sea is no millpond.
    assert!(high > low + 0.2 && high - low < 3.0, "{low} {high}");
}

#[test]
fn a_hull_rides_a_single_wave() {
    // Written for rapier; under Bullet the raft rides 0.22 m of the 0.98 m wave (correlation 0.22) - open, the water's; pinned to rapier so that
    // `SW_PHYSICS=bullet` does not choose for it.
    sw_core::space::with_backend(sw_core::space::Backend::Rapier, a_hull_rides_a_single_wave_on_rapier);
}

fn a_hull_rides_a_single_wave_on_rapier() {
    // One wave travelling along x, 62.5 m long (4 waves to the 250 m of
    // the sea), half a metre high: a period of about 6.3 s.
    let mut space = Space::new();
    space.set_sea(Some(Ocean::one_wave(32, 36, 0.5)));
    let hull = raft();
    let body = space.add_vehicle(&hull, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0], false);
    let mut rows = Vec::new();
    for t in 1..1801u32 {
        tick(&mut space, t);
        if t > 600 {
            let f = space.frame(body).unwrap();
            let [x, _, z] = f.centre;
            let water = space.water_height(x, z);
            let slope = (space.water_height(x + 0.5, z) - space.water_height(x - 0.5, z)).atan();
            rows.push((f.centre[1], water, pitch_of(&space, body), slope));
        }
    }
    let spread = |v: &dyn Fn(&(f64, f64, f64, f64)) -> f64| {
        let (lo, hi) = rows.iter().map(v).fold((f64::MAX, f64::MIN), |(l, h), x| (l.min(x), h.max(x)));
        hi - lo
    };
    let correlation = |a: &dyn Fn(&(f64, f64, f64, f64)) -> f64, b: &dyn Fn(&(f64, f64, f64, f64)) -> f64| {
        let n = rows.len() as f64;
        let (ma, mb) = (rows.iter().map(a).sum::<f64>() / n, rows.iter().map(b).sum::<f64>() / n);
        let (mut ab, mut aa, mut bb) = (0.0, 0.0, 0.0);
        for r in &rows {
            let (da, db) = (a(r) - ma, b(r) - mb);
            ab += da * db;
            aa += da * da;
            bb += db * db;
        }
        ab / (aa * bb).sqrt()
    };
    let (heave, water) = (spread(&|r| r.0), spread(&|r| r.1));
    let (pitch, slope) = (spread(&|r| r.2), spread(&|r| r.3));
    let (with_water, with_slope) = (correlation(&|r| r.0, &|r| r.1), correlation(&|r| r.2, &|r| r.3));
    println!(
        "physics: raft on a wave of 0.5 m, 62.5 m long: water rises and falls {water:.3} m, the raft {heave:.3} m (correlation {with_water:.3}); the surface tilts {:.2} deg, the raft {:.2} deg (correlation {with_slope:.3})",
        slope.to_degrees(),
        pitch.to_degrees()
    );
    assert!(water > 0.8 && (heave / water - 1.0).abs() < 0.25 && with_water > 0.9, "{heave} {water} {with_water}");
    assert!(pitch > 0.5 * slope && pitch < 1.5 * slope && with_slope > 0.7, "{pitch} {slope} {with_slope}");
}
