//! Rays and box tests in the library's own world, for a space that Bullet
//! does not step: what [`Space::ray_all`], [`Space::ray_solid`],
//! [`Space::pad_ray`] and [`Space::sphere_overlaps`] ask, answered by
//! Bullet's rules (`sw-bullet/src/shim.cpp`, `AllRay`, `SolidRay`) - a hit
//! of every child of a compound, a triangle met from its front only, a
//! solid the ray starts in left without one, groups and masks - and the
//! world shown to rays as it is now, not as the last step left it.

use rapier3d_f64::parry::partitioning::BvhNode;
use rapier3d_f64::prelude::*;

use super::{AllHit, BodyId, GroundObject, Space};

/// The group of the objects a [`Space::ray_solid`] does not ask (0x1400F77E0).
const PASSED: i32 = 0x1000;

/// Where a ray (its direction of length one, as long as `length`) enters a
/// solid, and which way that face looks; none when it starts inside.
fn enters(shape: &dyn Shape, pose: &Pose, ray: &Ray, length: f64) -> Option<(f64, Vector)> {
    let local = ray.inverse_transform_by(pose);
    if shape.contains_local_point(local.origin) {
        return None;
    }
    let hit = shape.cast_local_ray_and_get_normal(&local, length, true)?;
    Some((hit.time_of_impact, pose.rotation * hit.normal))
}

impl Space {
    /// A body just put in, or put elsewhere, between two steps: its
    /// colliders go where it is, rays see them there from now on, and it
    /// has its mass (the library otherwise does all three in a step).
    pub(super) fn body_seen(&mut self, handle: RigidBodyHandle) {
        if self.bullet.is_some() {
            return;
        }
        let world = &mut *self.world;
        if let Some(new) = world.bodies.get_mut(handle).filter(|b| b.is_dynamic() && b.mass() == 0.0) {
            new.recompute_mass_properties_from_colliders(&world.colliders);
        }
        let Some(rigid) = world.bodies.get(handle) else { return };
        let pose = *rigid.position();
        for &c in rigid.colliders() {
            let Some(collider) = world.colliders.get_mut(c) else { continue };
            let at = pose * collider.position_wrt_parent().copied().unwrap_or(Pose::IDENTITY);
            if *collider.position() != at {
                collider.set_position(at);
            }
            world.broad_phase.set_aabb(&world.integration_parameters, c, collider.compute_aabb());
        }
    }

    /// The same of a piece of the ground.
    pub(super) fn ground_seen(&mut self, handle: ColliderHandle) {
        if self.bullet.is_some() {
            return;
        }
        let world = &mut *self.world;
        if let Some(collider) = world.colliders.get(handle) {
            world.broad_phase.set_aabb(&world.integration_parameters, handle, collider.compute_aabb());
        }
    }

    /// The group and the mask of a collider: those it was given, else the
    /// ones Bullet gives a body without any (`sub_14084D0F0`,
    /// `read_collisions.md` 1.1) and the ground.
    fn proxy(&self, collider: &Collider) -> (i32, i32) {
        let groups = collider.collision_groups();
        if groups.memberships != Group::ALL || groups.filter != Group::ALL {
            return (groups.memberships.bits() as i32, groups.filter.bits() as i32);
        }
        match collider.parent().and_then(|p| self.world.bodies.get(p)) {
            Some(rigid) if rigid.is_dynamic() => (1, 127),
            Some(_) => (2, 125),
            None => (2, -1),
        }
    }

    /// Whether a ray or a box of this group and mask asks the collider at
    /// all. The library's own floor under the world is none of Bullet's, a
    /// sensor stands for a body without a shape.
    fn asks(&self, collider: &Collider, group: i32, mask: i32) -> bool {
        let (its_group, its_mask) = self.proxy(collider);
        its_group & mask != 0 && its_mask & group != 0 && !collider.is_sensor() && collider.shape().as_halfspace().is_none()
    }

    /// Every hit of the segment, with the collider it is of.
    fn library_hits(&self, from: [f64; 3], to: [f64; 3], group: i32, mask: i32) -> Vec<(ColliderHandle, AllHit)> {
        let mut out = Vec::new();
        let (start, end) = (Vector::from(from), Vector::from(to));
        let length = (end - start).length();
        if !(length > 0.0 && length.is_finite() && start.is_finite()) {
            return out;
        }
        let ray = Ray::new(start, (end - start) / length);
        let query = self.world.query_pipeline();
        for leaf in query.bvh.leaves(|node: &BvhNode| node.cast_ray(&ray, length) < f64::MAX) {
            let Some((collider, handle)) = query.colliders.get_unknown_gen(leaf) else { continue };
            if !self.asks(collider, group, mask) {
                continue;
            }
            let body = collider.parent().map(BodyId);
            let mut met = |child: i32, distance: f64, normal: Vector| {
                let point = start + ray.dir * distance;
                let hit = AllHit { body, ground: body.is_none(), child, fraction: distance / length, point: [point.x, point.y, point.z], normal: [normal.x, normal.y, normal.z] };
                out.push((handle, hit));
            };
            let pose = collider.position();
            if let Some(mesh) = collider.shape().as_trimesh() {
                let local = ray.inverse_transform_by(pose);
                for i in mesh.bvh().leaves(|node: &BvhNode| node.cast_ray(&local, length) < f64::MAX) {
                    let triangle = mesh.triangle(i);
                    let front = (triangle.b - triangle.a).cross(triangle.c - triangle.a);
                    if front.dot(local.dir) >= 0.0 {
                        continue;
                    }
                    if let Some(hit) = triangle.cast_local_ray_and_get_normal(&local, length, true) {
                        met(i as i32, hit.time_of_impact, pose.rotation * front.normalize());
                    }
                }
            } else if let Some(compound) = collider.shape().as_compound() {
                let local = ray.inverse_transform_by(pose);
                for i in compound.bvh().leaves(|node: &BvhNode| node.cast_ray(&local, length) < f64::MAX) {
                    let (at, shape) = &compound.shapes()[i as usize];
                    if let Some((distance, normal)) = enters(&**shape, at, &local, length) {
                        met(i as i32, distance, pose.rotation * normal);
                    }
                }
            } else if let Some((distance, normal)) = enters(collider.shape(), pose, &ray, length) {
                met(-1, distance, normal);
            }
        }
        out
    }

    pub(super) fn library_ray_all(&self, from: [f64; 3], to: [f64; 3], group: i32, mask: i32) -> Vec<AllHit> {
        self.library_hits(from, to, group, mask).into_iter().map(|(_, hit)| hit).collect()
    }

    pub(super) fn library_ray_solid(&self, from: [f64; 3], to: [f64; 3], group: i32, mask: i32) -> Vec<AllHit> {
        let hits = self.library_hits(from, to, group, mask).into_iter();
        hits.filter(|(c, _)| self.world.colliders.get(*c).is_some_and(|c| self.proxy(c).0 & PASSED == 0)).map(|(_, hit)| hit).collect()
    }

    /// With the object of the ground beside each hit on it: the collider,
    /// at its place.
    pub(super) fn library_pad_ray(&self, from: [f64; 3], to: [f64; 3], group: i32, mask: i32) -> Vec<(AllHit, Option<GroundObject>)> {
        let object = |c: ColliderHandle| {
            let pose = self.world.colliders.get(c)?.position();
            let axes = [Vector::X, Vector::Y, Vector::Z].map(|a| pose.rotation * a).map(|a| [a.x, a.y, a.z]);
            Some(GroundObject { id: c.into_raw_parts().0, origin: [pose.translation.x, pose.translation.y, pose.translation.z], axes })
        };
        let hits = self.library_hits(from, to, group, mask).into_iter();
        hits.map(|(c, hit)| (hit, if hit.ground { object(c) } else { None })).collect()
    }

    pub(super) fn library_sphere_overlaps(&self, centre: [f64; 3], radius: f64, group: i32, mask: i32) -> Vec<Option<BodyId>> {
        let half = Vector::new(radius, radius, radius);
        let around = Aabb::new(Vector::from(centre) - half, Vector::from(centre) + half);
        let query = self.world.query_pipeline();
        let mut out: Vec<Option<BodyId>> = Vec::new();
        for (_, collider) in query.intersect_aabb_conservative(around) {
            let body = collider.parent().map(BodyId);
            // A body is one object, whatever it is made of here.
            if (body.is_some() && out.contains(&body)) || !self.asks(collider, group, mask) || !collider.compute_aabb().intersects(&around) {
                continue;
            }
            out.push(body);
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::super::{with_backend, Backend};
    use super::*;

    /// Two triangles of the plane y = `y`, their front up.
    fn floor(y: f64) -> Vec<[f64; 3]> {
        let (a, b, c, d) = ([-9.0, y, -9.0], [-9.0, y, 9.0], [9.0, y, 9.0], [9.0, y, -9.0]);
        vec![a, b, c, a, c, d]
    }

    /// Bodies and ground are met by a ray in the tick they are put in, put
    /// elsewhere or taken out, before any step, from the front and by those
    /// whose groups let them through.
    #[test]
    fn a_ray_sees_the_world_as_it_is_now() {
        with_backend(Backend::Rapier, || {
            let mut space = Space::new();
            let down = |space: &Space, group: i32, mask: i32| {
                let mut y: Vec<f64> = space.ray_all([0.5, 5.0, 1.0], [0.5, -5.0, 1.0], group, mask).iter().map(|h| h.point[1]).collect();
                y.sort_by(f64::total_cmp);
                y
            };
            assert!(down(&space, 127, 255).is_empty());
            space.add_ground(&floor(-1.0));
            assert_eq!(down(&space, 127, 255).len(), 1);
            // From under it: the back of the triangles.
            assert!(space.ray_all([0.5, -5.0, 1.0], [0.5, 5.0, 1.0], 127, 255).is_empty());
            let (crate_, _) = space.add_movable(9, 1.0, [0.5, 2.0, 1.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3]);
            assert_eq!(down(&space, 127, 255).iter().filter(|y| **y > 1.0).count(), 1);
            assert!(down(&space, 0, 0).is_empty());
            // It starts in the body: no hit of it.
            let inside = space.ray_all([0.5, 2.0, 1.0], [0.5, 4.0, 1.0], 127, 255);
            assert!(inside.is_empty(), "{inside:?}");
            assert_eq!(space.sphere_overlaps([0.5, 2.0, 1.0], 0.5, 127, 255), [Some(crate_)]);
            space.set_pose(crate_, [0.5, 3.5, 1.0], [0.0, 0.0, 0.0, 1.0]);
            assert!(space.cast_ray([0.5, 5.0, 1.0], [0.0, -1.0, 0.0], 10.0, None).is_some_and(|h| h.body == Some(crate_) && h.distance < 1.6));
            assert!(space.sphere_overlaps([0.5, 2.0, 1.0], 0.5, 127, 255).is_empty());
            space.remove(crate_);
            assert!(space.cast_ray([0.5, 5.0, 1.0], [0.0, -1.0, 0.0], 10.0, None).is_some_and(|h| h.body.is_none() && (h.distance - 6.0).abs() < 1e-9));
        });
    }
}
