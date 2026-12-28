//! What the friction pads ([`crate::drive::pad`]) ask of the world.

use super::{AllHit, BodyId, GroundObject, Space, Wake};

impl Space {
    /// A pad's ray (`sub_140105570`, v1.15.33: every hit the group and the
    /// mask let through, the nearest first), each hit on the ground with
    /// the object of it.
    pub fn pad_ray(&self, from: [f64; 3], to: [f64; 3], group: i32, mask: i32) -> Vec<(AllHit, Option<GroundObject>)> {
        let mut hits = if self.bullet.is_some() { self.bullet_pad_ray(from, to, group, mask) } else { self.library_pad_ray(from, to, group, mask) };
        hits.sort_by(|a, b| a.0.fraction.total_cmp(&b.0.fraction));
        hits
    }

    /// As [`Space::push`] with [`Wake::Never`], beside whatever else pushes
    /// on the body: what stands on a body that is held ([`Space::hold`])
    /// goes on standing.
    pub fn push_beside(&mut self, body: BodyId, force: [f64; 3], at: [f64; 3]) {
        let place = |space: &Space| space.world.bodies.get(body.0).and_then(|rigid| (rigid.user_data as usize).checked_sub(1));
        let held = place(self).and_then(|p| self.pushed.get(p)).is_some_and(|p| p.held);
        self.push(body, force, at, Wake::Never);
        if held {
            if let Some(pushed) = place(self).and_then(|p| self.pushed.get_mut(p)) {
                pushed.changing = pushed.last;
                pushed.held = true;
            }
        }
    }
}
