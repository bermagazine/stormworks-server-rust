//! Two small fast vehicles that fly at each other (research of 2026-11-22,
//! `reference/notes/fast_crossing.md`): the original steps Bullet in fixed
//! sub-steps of 1/60, 1/120 or 1/180 s and finds contacts only between the
//! poses at the sub-steps' ends (discrete collision detection; no CCD on
//! vehicle bodies, and Bullet 2.87's CCD would pass over a compound anyway:
//! `btDiscreteDynamicsWorld::integrateTransformsInternal` asks
//! `isConvex()`). Two missiles closing faster than their lengths in a
//! sub-step jump past each other; slower ones mostly meet while already
//! deep inside each other, where the box-box test's least overlap is
//! sideways and the solver pushes them apart by split impulse, which
//! leaves no impulse: no damage (`sub_1404F70F0`, 500 N s) and no change
//! of speed for a warhead's impact sensor (`sub_140339C20`, 0x14033A021).

#[cfg(test)]
mod tests {
    use super::super::Physics;
    use crate::vehicle::{Definition, Vehicle};
    use sw_core::definition::{Catalog, ComponentDefinition, Surface, Voxel};
    use sw_core::space::backend::{with_bullet_settings, with_fast_contacts};
    use sw_core::space::{with_backend, Backend};
    use sw_proto::Transform;

    /// What one crossing came to.
    #[derive(Debug, Clone, Copy, Default)]
    pub(crate) struct Outcome {
        /// Sub-step contacts above 500 N s between the two, and the
        /// strongest.
        pub hard: usize,
        pub impulse: f64,
        /// The largest change of speed of either in one tick (what a
        /// warhead's impact sensor compares with its threshold).
        pub dv: f64,
        /// They came out on each other's far side.
        pub passed: bool,
        /// The share of its speed the first kept.
        pub kept: f64,
        /// How often the fast contacts (not the original's) held a body back.
        pub held: u64,
    }

    /// A rod of `length` blocks along x, `mass` kg in all.
    fn rod(catalog: &mut Catalog, length: i32, mass: f32) -> String {
        let squares = Surface::squares([0; 3]);
        let cell = vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
        catalog.insert("rod_block", ComponentDefinition { class: 0, mass: mass / length as f32, voxels: cell, buoyancy: squares, ..Default::default() });
        let mut c = String::new();
        for x in 0..length {
            c += &format!("<c d=\"rod_block\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\"/></o></c>");
        }
        format!("<vehicle><bodies><body unique_id=\"1\"><components>{c}</components></body></bodies></vehicle>")
    }

    /// Flies two copies of `definition` at each other along `axis`, each
    /// at `speed / 2`, from `gap` m apart (centre to centre), the second
    /// `lateral` m to the side, Bullet at `rate` sub-steps a second.
    pub(crate) fn cross(definition: &Definition, axis: usize, speed: f64, gap: f64, lateral: f64, rate: u32, fast: f64) -> Outcome {
        with_backend(Backend::Bullet, || {
            with_bullet_settings(rate, false, true, || with_fast_contacts(fast, || {
                let mut physics = Physics::new(None, Vec::new());
                let side = (axis + 2) % 3;
                let mut vehicles = Vec::new();
                for (k, along) in [(1u32, -gap / 2.0), (2, gap / 2.0)] {
                    let mut pos = [0.0, 3000.0, 0.0];
                    pos[axis] = along;
                    if k == 2 {
                        pos[side] += lateral;
                    }
                    let mut d = definition.clone();
                    let logic = d.logic.take();
                    vehicles.push(Vehicle { transform: Transform { pos, ..Transform::default() }, definition: d, logic, ..crate::vehicle::tests::small(k) });
                }
                for v in &mut vehicles {
                    assert!(physics.add(v));
                }
                let ids: Vec<_> = physics.bodies.iter().map(|b| b.pieces[0].id).collect();
                for (k, id) in ids.iter().enumerate() {
                    let f = physics.space.frame(*id).unwrap();
                    let mut v = [0.0; 3];
                    v[axis] = if k == 0 { speed / 2.0 } else { -speed / 2.0 };
                    physics.space.set_frame(*id, f.centre, f.rotation, v, [0.0; 3]);
                }
                let mut out = Outcome::default();
                let mut last: Vec<[f64; 3]> = ids.iter().map(|id| physics.space.frame(*id).unwrap().velocity).collect();
                let ticks = ((gap + 20.0) / speed * 60.0).ceil() as u32 + 10;
                for tick in 1..=ticks {
                    physics.step(&mut vehicles, tick);
                    for c in physics.space.hard_contacts() {
                        if c.bodies.iter().all(|b| b.is_some_and(|b| ids.contains(&b))) {
                            out.hard += 1;
                            out.impulse = out.impulse.max(c.impulse);
                        }
                    }
                    for (k, id) in ids.iter().enumerate() {
                        let v = physics.space.frame(*id).unwrap().velocity;
                        let d = [v[0] - last[k][0], v[1] - last[k][1], v[2] - last[k][2]];
                        // Gravity alone gives 10/60 a tick.
                        out.dv = out.dv.max((d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt());
                        last[k] = v;
                    }
                }
                let at: Vec<_> = ids.iter().map(|id| physics.space.frame(*id).unwrap()).collect();
                out.passed = at[0].centre[axis] > at[1].centre[axis];
                out.kept = at[0].velocity[axis] / (speed / 2.0);
                out.held = physics.space.fast_count();
                out
            }))
        })
    }

    /// Runs `phases` crossings each started a fraction of a sub-step's
    /// closing further apart (where in the sub-step the meeting falls is
    /// what decides), and tells how many met hard and how many passed.
    fn sweep(label: &str, definition: &Definition, axis: usize, length: f64, lateral: f64, rates: &[u32], speeds: &[f64], phases: u32, fast: f64) {
        for &rate in rates {
            for &speed in speeds {
                let step = speed / f64::from(rate);
                let (mut met, mut sensed, mut passed, mut any) = (0, 0, 0, 0);
                let mut most = 0.0f64;
                for k in 0..phases {
                    let gap = 30.0 + step * f64::from(k) / f64::from(phases);
                    let o = cross(definition, axis, speed, gap, lateral, rate, fast);
                    met += usize::from(o.hard > 0);
                    any += usize::from(o.dv > 1.0);
                    sensed += usize::from(o.dv >= 50.0);
                    passed += usize::from(o.passed && o.kept > 0.9);
                    most = most.max(o.impulse);
                }
                // The share of sub-steps that find them overlapping at all
                // (sum of lengths over the closing a sub-step), and that
                // find them within one cross-section of first touch.
                let overlap = (2.0 * length / step).min(1.0);
                eprintln!(
                    "physics: crossing: fast {fast} {label} lateral {lateral:.3} rate {rate} closing {speed:6.0} m/s ({step:5.2} m a sub-step): of {phases}: hard contact {met}, dv>1 m/s {any}, dv>=50 (warhead sensor 50) {sensed}, passed untouched {passed}; strongest {most:.0} N s; overlap seen at most {:.0}%",
                    overlap * 100.0
                );
            }
        }
    }

    /// Not the original's fast contacts: two 4 m rods closing at 600 m/s
    /// under 60 sub-steps a second (10 m a sub-step) are met face on in
    /// every phase, hard enough for a warhead's sensor at 50 m/s; without
    /// them (the original) nothing is held back and most phases pass.
    #[test]
    fn fast_contacts_make_fast_rods_meet() {
        let mut catalog = Catalog::empty();
        let text = rod(&mut catalog, 16, 80.0);
        let definition = Definition::parse(&text, Some(&mut catalog)).unwrap();
        let mut passed = 0;
        for k in 0..4 {
            let gap = 30.0 + 10.0 * f64::from(k) / 4.0;
            let off = cross(&definition, 0, 600.0, gap, 0.0, 60, 0.0);
            assert_eq!(off.held, 0, "{off:?}");
            passed += usize::from(off.passed);
            let on = cross(&definition, 0, 600.0, gap, 0.0, 60, 0.25);
            println!("physics: crossing: gap {gap}: off {off:?}, on {on:?}");
            assert!(on.held > 0 && on.hard > 0 && on.dv >= 50.0 && !on.passed, "{on:?}");
        }
        assert!(passed >= 2, "{passed} of 4 passed without the fast contacts");
    }

    /// The sweep: a rod missile of 16 blocks (4 m, 1 x 1 voxel, 80 kg),
    /// head on and a quarter voxel aside; then a guided missile when
    /// `SW_MISSILE` names its file (with `SW_GAME_ROM`). Prints; set
    /// `SW_CROSSING=1`.
    #[test]
    fn fast_vehicles_met_head_on() {
        if std::env::var("SW_CROSSING").is_err() {
            return;
        }
        let rates = [60, 120, 180];
        let speeds = [20.0, 40.0, 80.0, 150.0, 300.0, 450.0, 600.0, 900.0, 1200.0];
        let phases = std::env::var("SW_CROSSING_PHASES").ok().and_then(|v| v.parse().ok()).unwrap_or(12);
        // `SW_CROSSING_FAST=0.25`: with the fast contacts (not the
        // original's) at that threshold.
        let fast: f64 = std::env::var("SW_CROSSING_FAST").ok().and_then(|v| v.parse().ok()).unwrap_or(0.0);
        let mut catalog = Catalog::empty();
        let text = rod(&mut catalog, 16, 80.0);
        let definition = Definition::parse(&text, Some(&mut catalog)).unwrap();
        for lateral in [0.0, 0.0625, 0.125] {
            sweep("rod 4 m 80 kg", &definition, 0, 4.0, lateral, &rates, &speeds, phases, fast);
        }
        if let (Ok(file), Ok(rom)) = (std::env::var("SW_MISSILE"), std::env::var("SW_GAME_ROM")) {
            let text = std::fs::read_to_string(&file).unwrap();
            let mut catalog = Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
            let definitions = Definition::cut(&text, Some(&mut catalog)).unwrap();
            let definition = &definitions[0];
            // Its length along z, from the bodies' voxels.
            let zs: Vec<i32> = definition.component_plans.iter().flatten().map(|c| c.position[2]).collect();
            let length = f64::from(zs.iter().max().unwrap() - zs.iter().min().unwrap() + 1) * 0.25;
            eprintln!("physics: crossing: {file}: {} bodies, {} kg, about {length} m along z", definition.bodies.len(), definition.mass);
            for lateral in [0.0, 0.125] {
                sweep("guided missile", definition, 2, length, lateral, &rates, &speeds, phases, fast);
            }
        }
    }
}
