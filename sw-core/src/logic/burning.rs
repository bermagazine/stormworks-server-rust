//! The fires of a vehicle's bodies as its logic keeps them
//! ([`crate::fire`]): each body's fire set, what it goes by, which door
//! object is which door, and which joint halves are each other's.

use crate::hash::HashMap;
use std::sync::Arc;

use super::Logic;
use crate::damage::Changed;
use crate::drive::BodyFrame;
use crate::fire::{Around, BodyFire, Geometry, Place, Tank, Water};
use crate::fluid::Volume;

/// Whose a door object is, for whether it is open (`D+122`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Door {
    /// A custom frame's: the seal's `open` (its place in the seals).
    Seal(u32),
    /// A door that is one component: its tick's (`[comp+752]+122`).
    Component(u32),
    /// A turret ring's, made open (`sub_140419C00`, v1.15.33: `D+122` 1);
    /// nothing shuts it.
    Ring,
    /// None of these: it stays shut.
    Shut,
}

impl Door {
    /// Whether fire goes through it (`D+122`, `sub_1403F6320`).
    fn is_open(self, body: u32, seals: &[crate::custom_door::Seal], doors: &[super::moving::Door]) -> bool {
        match self {
            Door::Ring => true,
            Door::Seal(s) => seals.get(s as usize).is_some_and(|s| s.open),
            Door::Component(c) => doors.iter().any(|d| d.body == body && d.component == c && d.open_to_water()),
            Door::Shut => false,
        }
    }
}

/// The fires of a vehicle.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Fires {
    geometry: Vec<Arc<Geometry>>,
    bodies: Vec<BodyFire>,
    doors: Vec<Vec<Door>>,
    /// Each joint half's other half, by body and component.
    partners: HashMap<(u32, u32), (u32, u32)>,
    /// The components (body, place in it) that were put on the list of
    /// what catches fire this tick (`sub_14028DA40`): a broken engine or
    /// battery, a boiling coolant. The next [`Logic::fire_tick`] sets them
    /// alight.
    alight: Vec<(u32, u32)>,
}

/// What a tick of a vehicle's fires did.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct FireTick {
    /// Components that burning gave the damage 1, for `onVehicleDamaged`.
    pub changed: Vec<Changed>,
    /// Bodies whose fire went out in this tick: the peer's request 91.
    pub out: Vec<u32>,
}

impl Fires {
    /// The joint halves of the vehicle (`crate::joint::pairs`).
    pub(super) fn set_partners(&mut self, pairs: &[crate::joint::Pair]) {
        for p in pairs {
            let (a, b) = ((p.a.0 as u32, p.a.1 as u32), (p.b.0 as u32, p.b.1 as u32));
            self.partners.insert(a, b);
            self.partners.insert(b, a);
        }
    }

    /// The other half of a joint half, by body and component.
    pub(super) fn partner(&self, body: u32, component: u32) -> Option<(u32, u32)> {
        self.partners.get(&(body, component)).copied()
    }

    /// What the layout knows of the bodies' hulls and doors.
    pub(super) fn fit(&mut self, layout: &crate::state::Layout) {
        self.geometry = layout.fire.clone();
        self.bodies = self.geometry.iter().map(|g| BodyFire::new(g.volumes())).collect();
        self.doors = layout
            .door_objects
            .iter()
            .enumerate()
            .map(|(b, objects)| {
                objects
                    .iter()
                    .enumerate()
                    .map(|(d, object)| match object.door {
                        Some(c) => Door::Component(c as u32),
                        None if object.custom => layout
                            .door_seals
                            .iter()
                            .position(|s| s.body == b as u32 && s.index == d as u32)
                            .map_or(Door::Shut, |s| Door::Seal(s as u32)),
                        None if object.ring.is_some() => Door::Ring,
                        None => Door::Shut,
                    })
                    .collect()
            })
            .collect();
    }

    /// Whether some body burns, or did in the last tick, or something is
    /// about to catch fire.
    pub fn any(&self) -> bool {
        !self.alight.is_empty() || self.bodies.iter().any(|b| !b.is_quiet())
    }

    /// The list of what catches fire, for the tests.
    #[cfg(test)]
    pub(super) fn about_to_burn(&self) -> &[(u32, u32)] {
        &self.alight
    }

    /// Puts a component on the list of what catches fire.
    pub(super) fn light(&mut self, body: u32, component: u32) {
        self.alight.push((body, component));
    }

    /// The fire set of a body.
    pub fn body(&self, body: u32) -> Option<&BodyFire> {
        self.bodies.get(body as usize)
    }
}

impl Logic {
    /// The fires of the vehicle's bodies.
    pub fn fires(&self) -> &Fires {
        &self.fires
    }

    /// A spot of a body set alight (`sub_1403B01A0`): `at` is in the
    /// body's grid, metres (its position from the centre of mass plus the
    /// body's offset `body+1824`).
    pub fn ignite(&mut self, body: u32, at: [f32; 3]) {
        let cell = crate::damage::voxel(at);
        let (Some(geometry), Some(fire)) = (self.fires.geometry.get(body as usize), self.fires.bodies.get_mut(body as usize)) else { return };
        fire.ignite(geometry, cell);
    }

    /// Whether a cell within one of the spot `at` (the body's grid,
    /// metres) burns (`sub_1403A53C0`).
    pub fn fire_near(&self, body: u32, at: [f32; 3]) -> bool {
        self.fires.bodies.get(body as usize).is_some_and(|f| f.near(crate::damage::voxel(at)))
    }

    /// What was about to catch fire does not: an invulnerable vehicle's
    /// parts are not put on the list (`sub_14028DA40`, whose last argument
    /// is the vehicle's record's `+72`, handed on by `sub_14041FEC0`).
    pub fn spare_from_fire(&mut self) {
        self.fires.alight.clear();
    }

    /// The compartment a point of a body (its grid, metres) is in, by its
    /// index in the vehicle's fluids: the cell test of `sub_1403F3700` of
    /// v1.15.33.
    pub fn compartment_at(&self, body: u32, at: [f64; 3]) -> Option<usize> {
        let compartments = &self.drive().fluids.compartments;
        if compartments.is_empty() {
            return None;
        }
        let cell = at.map(|v| (v * 4.0 + 0.5).floor() as i32);
        let within = |c: &crate::fluid::net::Compartment| c.body == body && (0..3).all(|k| (c.low[k]..=c.high[k]).contains(&cell[k]));
        if !compartments.iter().any(within) {
            return None;
        }
        let nth = self.fires.geometry.get(body as usize)?.volume_of(cell)?;
        compartments.iter().enumerate().filter(|(_, c)| c.body == body).nth(nth).map(|(i, _)| i)
    }

    /// A body's fire put out (`sub_1403B9040`).
    pub fn extinguish(&mut self, body: u32) {
        if let Some(fire) = self.fires.bodies.get_mut(body as usize) {
            fire.clear();
        }
    }

    /// A drop of a spray met the body at `at` (its grid, metres; v1.15.33
    /// `sub_1403F85A0`): what burns within 8 cells of it goes out. The
    /// body's next tick finds nothing left and asks for event 152.
    pub fn put_out_near(&mut self, body: u32, at: [f32; 3]) {
        if let Some(fire) = self.fires.bodies.get_mut(body as usize) {
            if !fire.is_quiet() {
                fire.put_out_near(crate::damage::voxel(at));
            }
        }
    }

    /// Every body's fire put out (a workbench, a teleport).
    pub fn extinguish_all(&mut self) {
        for fire in &mut self.fires.bodies {
            fire.clear();
        }
    }

    /// One tick of the fires of the bodies (`sub_1403A29E0` in each
    /// body's tick, the damage of what burns after it, the water's test
    /// after it, `sub_1403CBF60`), then the joint halves the fire reached
    /// set alight (the vehicles' tick, `sub_140458460`). `frames` are the
    /// bodies' places (their centres the origins of their grids); a body
    /// without one does not tick; `centres` are where their centres of
    /// mass are in their grids, the rigid bodies' places. `sea` gives the
    /// water about a body.
    pub fn fire_tick(&mut self, frames: &[BodyFrame], centres: &[[f32; 3]], vehicle_damage: bool, sea: &mut dyn FnMut(u32, &BodyFrame) -> Box<dyn Water>) -> FireTick {
        let mut done = FireTick::default();
        if !self.fires.any() {
            return done;
        }
        // What the parts' ticks put on the list, with `vehicle_damage`
        // only (`sub_14028DA40`): set alight whole after every body's
        // fire ticked (`sub_1404AC420`, its loop over the vehicles' list
        // `+112`), as are the joints' other halves.
        let mut alight = std::mem::take(&mut self.fires.alight);
        if !vehicle_damage {
            alight.clear();
        }
        for b in 0..self.fires.bodies.len() {
            let Some(frame) = frames.get(b) else { continue };
            let body = b as u32;
            if self.fires.bodies[b].is_quiet() {
                continue;
            }
            let geometry = self.fires.geometry[b].clone();
            let doors = self.fires.doors.get(b).cloned().unwrap_or_default();
            let (seals, moving, damage, partners) = (&self.misc.seals, &self.moving, &self.damage, &self.fires.partners);
            let open = |object: u32| doors.get(object as usize).is_some_and(|door| door.is_open(body, seals, &moving.doors));
            let component_at = |cell: [i32; 3]| damage.component_at(body, cell);
            let partner = |component: u32| partners.get(&(body, component)).copied();
            let centre = centres.get(b).copied().unwrap_or_default().map(f64::from);
            let around = Around { body, height: frame.world(centre)[1], vehicle_damage, open: &open, component_at: &component_at, partner: &partner };
            let mut volumes: Vec<&mut Volume> = self.drive.fluids.compartments.iter_mut().filter(|c| c.body == body).map(|c| &mut c.v).collect();
            let burnt = self.fires.bodies[b].tick(&geometry, &around, &mut volumes);
            drop(volumes);
            if burnt.out {
                done.out.push(body);
            }
            // What burns and has no damage gets 1 (`sub_1403AAAE0`), told
            // to the addons with this body's index and that component's
            // voxel.
            for (on, component) in burnt.burning {
                if self.damage.value(on, component) == 0 {
                    self.damage.set(on, component, 1);
                    let voxel = self.damage.place(on, component).unwrap_or_default();
                    done.changed.push(Changed { body, component, voxel, amount: 1 });
                }
            }
            alight.extend(burnt.alight);
            // The water (`sub_1403CBF60`).
            let water = sea(body, frame);
            let tanks: Vec<Tank<'_>> = self
                .drive
                .fluids
                .compartments
                .iter()
                .filter(|c| c.body == body)
                .map(|c| {
                    let (low, high) = crate::fluid::net::compartment_heights(frame, c.low, c.high);
                    Tank { volume: &c.v, low, high }
                })
                .collect();
            self.fires.bodies[b].drown(frame, water.as_ref(), &tanks);
        }
        for (body, component) in alight {
            if let (Some(geometry), Some(fire)) = (self.fires.geometry.get(body as usize), self.fires.bodies.get_mut(body as usize)) {
                fire.ignite_component(geometry, component);
            }
        }
        done
    }
}

#[cfg(test)]
mod tests {
    use crate::logic::flooding::tests::{built, open};
    use crate::logic::Logic;

    /// A door lets fire through while it is open, a turret ring always
    /// (`D+122` is made 1 by `sub_140419C00` and nothing sets it).
    #[test]
    fn fire_goes_through_an_open_door_and_a_turret_ring() {
        let (mut logic, mut layout) = built(7, &[], Some(3));
        let passes = |logic: &Logic| logic.fires.doors[0][0].is_open(0, &logic.misc.seals, &logic.moving.doors);
        open(&mut logic, true);
        assert!(passes(&logic));
        open(&mut logic, false);
        assert!(!passes(&logic));
        let object = &mut layout.door_objects[0][0];
        (object.door, object.ring) = (None, Some(0));
        logic.fires.fit(&layout);
        assert!(passes(&logic));
    }
}
