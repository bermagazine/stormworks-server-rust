//! Custom doors (class 30, `door_frame_*` / `door_panel_*`): a closed ring
//! of frame pieces on one body is a door object of the body's hull, given
//! to the ring's controller; a closed ring of panel pieces on another body
//! of the vehicle whose box fits the frame's opening is its panel. Each
//! tick the host looks whether the panel sits shut in the frame and welds
//! it there while the controller's input is on
//! (`reference/notes/misc_classes.md` 3, read in IDA for this, v1.15.26):
//!
//! * the rings, `sub_1403C5CF0` (`state::volumes::door_objects`,
//!   `panel_mounts`): a frame's object is made apart (`D+122 = 1`,
//!   0x1403C682B) and handed to the last controller of its ring
//!   (`controller+328`, 0x1403C68BE);
//! * the pairing, `sub_1403D3950` ([`pair`]): a mount of another body,
//!   not yet taken, with the frame object's base and normal and the same
//!   side, up and sizes - or the two swapped, in which case the mount's
//!   are swapped to match - becomes the object's panel (`D+0`), and the
//!   object is shut (`D+122 = 0`, 0x1403D3B38);
//! * the controller's tick `sub_1402E96E0` ([`Seal::control`]): `D+123 =
//!   input_bool_1 (+360)`, `output_bool_1 (+392) = D+122 == 0`;
//! * the host's tick `sub_1403AD3B0` ([`Seal::tick`]);
//! * event 132 `update_door_seal_state` (`sub_1402E9360`), to every peer
//!   that is not the host, on each change of `D+122` or `D+124`.

use crate::state::{DoorObject, PanelMount};

/// The test of `sub_1403AD3B0` for a panel apart from its frame: the
/// squared distance of the two bases (`0.004999999888241291`, the f32
/// 0.005 widened) and of each pair of directions (`0.001`, f32).
pub const APART: f64 = 0.004_999_999_888_241_291;
pub const TURNED: f32 = 0.001;

/// What of a ring is compared and welded: its directions, sizes and base
/// cell.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Geometry {
    pub side: [i32; 3],
    pub up: [i32; 3],
    pub side_dist: i32,
    pub up_dist: i32,
    pub base: [i32; 3],
}

/// A custom frame's door object as the world keeps it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Seal {
    /// The body of the vehicle's document the frame is on, and the
    /// object's place among that body's door objects (what event 132
    /// names it by).
    pub body: u32,
    pub index: u32,
    /// The controller it was given to, by its place among its body's
    /// components.
    pub controller: Option<u32>,
    pub frame: Geometry,
    /// The panel (`D+0`): the body it is on and its mount, as matched.
    pub panel: Option<(u32, Geometry)>,
    /// `D+122`: apart (open); `D+123`: the controller's input; `D+124`:
    /// welded.
    pub open: bool,
    pub input: bool,
    pub welded: bool,
}

/// What the host's tick asks the world to do with a seal's weld.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Weld {
    /// `sub_1400F6A80`: a fixed constraint, both frames unturned, between
    /// the frame's body at `origins[0]` and the panel's at `origins[1]`
    /// (from each body's centre of mass, in metres).
    Make { origins: [[f64; 3]; 2] },
    /// `sub_1400F6BC0`.
    Break,
}

/// Where the frame's body and the panel's body are: a cell's middle in
/// the world, and a direction of the grid turned into the world.
pub trait Bodies {
    /// `cell * 0.25 - com` in the body's frame, as f32 the way the
    /// original rounds it, then into the world.
    fn point(&self, body: u32, local: [f32; 3]) -> [f64; 3];
    fn turn(&self, body: u32, direction: [f32; 3]) -> [f32; 3];
    /// The body's centre of mass in its grid (`body+1824`), metres.
    fn centre(&self, body: u32) -> [f32; 3];
}

fn float(v: [i32; 3]) -> [f32; 3] {
    v.map(|c| c as f32)
}

fn squared(a: [f32; 3], b: [f32; 3]) -> f32 {
    // `((x)^2 + (y)^2) + (z)^2` in the order of 0x1403AD7C0: z first,
    // then y, then x.
    let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    (d[2] * d[2] + d[1] * d[1]) + d[0] * d[0]
}

impl Seal {
    /// A custom frame's door object made from the hull's rings, with its
    /// panel as [`pair`] matched it.
    pub fn of(body: u32, index: u32, object: &DoorObject, panel: Option<(u32, &PanelMount)>) -> Seal {
        let frame = Geometry { side: object.side, up: object.up, side_dist: object.side_dist, up_dist: object.up_dist, base: object.base };
        let panel = panel.map(|(b, m)| (b, Geometry { side: m.side, up: m.up, side_dist: m.side_dist, up_dist: m.up_dist, base: m.base }));
        // Made apart (0x1403C682B), shut when a panel was matched
        // (0x1403D3B38).
        Seal { body, index, controller: object.controller.map(|c| c as u32), frame, open: panel.is_none(), panel, input: false, welded: false }
    }

    /// The controller's tick, `sub_1402E96E0`: its input is the weld's,
    /// its output whether the panel sits shut.
    pub fn control(&mut self, input: bool) -> bool {
        self.input = input;
        !self.open
    }

    /// The host's tick, `sub_1403AD3B0` (0x1403AD43B..0x1403ADD3B): with a
    /// panel, whether it is apart from its frame (unless welded), then the
    /// weld. `joined`: the weld's constraint is there (`D+8`). Returns
    /// (welded, open) as event 132 (`sub_1402E9360`) is to tell them after
    /// each change - up to two in one tick - and what the world is to do.
    pub fn tick(&mut self, bodies: &impl Bodies, joined: bool) -> (Vec<(bool, bool)>, Option<Weld>) {
        let Some((panel_body, panel)) = self.panel else { return (Vec::new(), None) };
        let mut told = Vec::new();
        let frame = self.frame;
        if !self.welded {
            let (ca, cb) = (bodies.centre(self.body), bodies.centre(panel_body));
            let local = |base: [i32; 3], c: [f32; 3]| [0, 1, 2].map(|i| base[i] as f32 * 0.25 - c[i]);
            let pa = bodies.point(self.body, local(frame.base, ca));
            let pb = bodies.point(panel_body, local(panel.base, cb));
            let (side_a, up_a) = (bodies.turn(self.body, float(frame.side)), bodies.turn(self.body, float(frame.up)));
            let (side_b, up_b) = (bodies.turn(panel_body, float(panel.side)), bodies.turn(panel_body, float(panel.up)));
            let d = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
            let apart = d[0] * d[0] + d[1] * d[1] + d[2] * d[2] >= APART || squared(up_b, up_a) >= TURNED || squared(side_b, side_a) >= TURNED;
            if apart != self.open {
                self.open = apart;
                told.push((self.welded, self.open));
            }
        }
        let mut weld = None;
        if !self.open && self.input && !self.welded {
            // The middle of the opening, from each base (0x1403AD906..).
            let half = |a: i32, b: i32, c: i32, d: i32| (a.wrapping_mul(c) as f32 + b.wrapping_mul(d) as f32) * 0.5;
            let off = [0, 1, 2].map(|i| half(frame.side[i], frame.up[i], frame.side_dist, frame.up_dist));
            let (ca, cb) = (bodies.centre(self.body), bodies.centre(panel_body));
            let at = |base: [i32; 3], c: [f32; 3]| [0, 1, 2].map(|i| f64::from((base[i] as f32 + off[i]) * 0.25 - c[i]));
            self.welded = true;
            told.push((self.welded, self.open));
            if !joined {
                weld = Some(Weld::Make { origins: [at(frame.base, ca), at(panel.base, cb)] });
            }
        }
        if !self.input && self.welded {
            self.welded = false;
            told.push((self.welded, self.open));
            weld = Some(Weld::Break);
        }
        (told, weld)
    }
}

/// `sub_1403D3950`: the panels of the door objects of every body of a
/// vehicle, from the mounts of the other bodies. `bodies` has, in the
/// vehicle's order, each body's door objects and mounts; a mount that is
/// matched turned is swapped to match. Returned: for each body, for each
/// door object, its panel (body, mount), the last one matched.
pub fn pair(objects: &[Vec<DoorObject>], mounts: &mut [Vec<PanelMount>]) -> Vec<Vec<Option<(u32, u32)>>> {
    let mut panels: Vec<Vec<Option<(u32, u32)>>> = objects.iter().map(|o| vec![None; o.len()]).collect();
    let mut taken: Vec<Vec<bool>> = mounts.iter().map(|m| vec![false; m.len()]).collect();
    for (a, doors) in objects.iter().enumerate() {
        for (d, door) in doors.iter().enumerate() {
            for b in 0..mounts.len() {
                if a == b {
                    continue;
                }
                for (j, mount) in mounts[b].iter_mut().enumerate() {
                    if taken[b][j] || mount.base != door.base || mount.normal != door.normal {
                        continue;
                    }
                    let same = mount.side == door.side && mount.up == door.up && mount.side_dist == door.side_dist && mount.up_dist == door.up_dist;
                    let turned = mount.side == door.up && mount.up == door.side && mount.up_dist == door.side_dist && mount.side_dist == door.up_dist;
                    if !(same || turned) {
                        continue;
                    }
                    if !same {
                        std::mem::swap(&mut mount.side, &mut mount.up);
                        std::mem::swap(&mut mount.side_dist, &mut mount.up_dist);
                    }
                    taken[b][j] = true;
                    panels[a][d] = Some((b as u32, j as u32));
                }
            }
        }
    }
    panels
}

#[cfg(test)]
mod tests {
    use super::*;

    fn object(base: [i32; 3], side: [i32; 3], up: [i32; 3], dists: [i32; 2]) -> DoorObject {
        DoorObject { normal: [0, 0, 1], side, up, side_dist: dists[0], up_dist: dists[1], base, custom: true, controller: Some(4), door: None, ring: None }
    }

    fn mount(base: [i32; 3], side: [i32; 3], up: [i32; 3], dists: [i32; 2]) -> PanelMount {
        PanelMount { normal: [0, 0, 1], side, up, side_dist: dists[0], up_dist: dists[1], base }
    }

    #[test]
    fn a_mount_of_another_body_with_the_frames_opening_is_its_panel_turned_or_not() {
        let objects = vec![vec![object([1, 1, 0], [1, 0, 0], [0, 1, 0], [2, 3])], vec![], vec![]];
        let mut mounts = vec![
            // On the frame's own body: never.
            vec![mount([1, 1, 0], [1, 0, 0], [0, 1, 0], [2, 3])],
            // Another size: no.
            vec![mount([1, 1, 0], [1, 0, 0], [0, 1, 0], [3, 3])],
            // Turned: matched and swapped.
            vec![mount([1, 1, 0], [0, 1, 0], [1, 0, 0], [3, 2])],
        ];
        let panels = pair(&objects, &mut mounts);
        assert_eq!(panels, vec![vec![Some((2, 0))], vec![], vec![]]);
        assert_eq!(mounts[2][0], mount([1, 1, 0], [1, 0, 0], [0, 1, 0], [2, 3]));
        let seal = Seal::of(0, 0, &objects[0][0], Some((2, &mounts[2][0])));
        assert!(!seal.open && seal.controller == Some(4));
        assert!(Seal::of(0, 0, &objects[0][0], None).open);
    }

    /// Two bodies; the second can be turned about the z axis through the
    /// world origin by `angle`.
    struct Two {
        angle: f64,
    }

    impl Bodies for Two {
        fn point(&self, body: u32, l: [f32; 3]) -> [f64; 3] {
            let c = self.centre(body).map(f64::from);
            let l = [0, 1, 2].map(|i| f64::from(l[i]) + c[i]);
            if body == 0 {
                return l;
            }
            let (s, c) = self.angle.sin_cos();
            [c * l[0] - s * l[1], s * l[0] + c * l[1], l[2]]
        }
        fn turn(&self, body: u32, d: [f32; 3]) -> [f32; 3] {
            let (s, c) = if body == 0 { (0.0, 1.0) } else { self.angle.sin_cos() };
            let d = d.map(f64::from);
            [c * d[0] - s * d[1], s * d[0] + c * d[1], d[2]].map(|v| v as f32)
        }
        fn centre(&self, body: u32) -> [f32; 3] {
            [0.0, 0.0, if body == 0 { 0.5 } else { 0.25 }]
        }
    }

    #[test]
    fn the_panel_is_apart_when_moved_welds_while_the_input_is_on_and_lets_go() {
        let object = object([1, 1, 0], [1, 0, 0], [0, 1, 0], [2, 3]);
        let mount = mount([1, 1, 0], [1, 0, 0], [0, 1, 0], [2, 3]);
        let mut seal = Seal::of(0, 3, &object, Some((1, &mount)));
        // Shut and not asked to weld: nothing.
        assert_eq!(seal.tick(&Two { angle: 0.0 }, false), (vec![], None));
        assert!(seal.control(false));
        // Swung out: apart, the controller says so.
        assert_eq!(seal.tick(&Two { angle: 0.3 }, false), (vec![(false, true)], None));
        assert!(seal.open && !seal.control(true));
        // Asked to weld while apart: not yet.
        assert_eq!(seal.tick(&Two { angle: 0.3 }, false), (vec![], None));
        // Back in: shut and welded in one tick, at the middle of the
        // opening from each body's centre of mass.
        let (told, weld) = seal.tick(&Two { angle: 0.0 }, false);
        assert_eq!(told, vec![(false, false), (true, false)]);
        assert!(seal.welded && !seal.open);
        assert_eq!(weld, Some(Weld::Make { origins: [[0.5, 0.625, -0.5], [0.5, 0.625, -0.25]] }));
        // Welded, the test is not made, whatever the bodies do.
        assert_eq!(seal.tick(&Two { angle: 0.3 }, true), (vec![], None));
        // Input off: let go; the test is made again from the next tick.
        seal.control(false);
        assert_eq!(seal.tick(&Two { angle: 0.3 }, true), (vec![(false, false)], Some(Weld::Break)));
        assert!(!seal.open && !seal.welded);
        assert_eq!(seal.tick(&Two { angle: 0.3 }, false), (vec![(false, true)], None));
        assert!(seal.open);
    }

    #[test]
    fn a_frame_without_a_panel_stays_apart_and_its_controller_says_zero() {
        let mut seal = Seal::of(0, 0, &object([0; 3], [1, 0, 0], [0, 1, 0], [1, 1]), None);
        assert!(!seal.control(true));
        assert_eq!(seal.tick(&Two { angle: 0.0 }, false), (vec![], None));
    }
}
