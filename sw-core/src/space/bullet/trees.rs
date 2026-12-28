//! The bodies of the tiles' trees ([`crate::forest`]), Bullet's alone: a
//! standing tree is a static capsule, one that is down a loose box. They
//! count as ground wherever the space tells what was met; only
//! [`HardContact::trees`](super::super::HardContact) names them.

use sw_bullet::Pose;

use super::super::Space;
use super::GROUND_OBJECT;

/// A standing tree's user value has this bit and its number, one that is
/// down only [`DOWN`].
const TREE: u64 = 1 << 61;
const DOWN: u64 = 1 << 60;

/// Whether a user value is a tree's, standing or not.
pub(super) fn is_tree(user: u64) -> bool {
    user & (GROUND_OBJECT | TREE | DOWN) > GROUND_OBJECT && super::is_ground(user)
}

/// The number of a standing tree.
pub(super) fn number(user: u64) -> Option<u32> {
    (super::is_ground(user) && user & TREE != 0).then_some(user as u32)
}

/// A tree's body.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TreeBody(sw_bullet::Body);

/// Bullet's default friction, and what the body of a tree that is down
/// weighs, in kg (`sub_1404BDF30`).
const FRICTION: f64 = 0.5;
const MASS: f64 = 2500.0;

/// The place `up` metres along a tree's trunk from its foot, turned as it
/// leans.
fn along(foot: [f64; 3], up: f64, lean: [f64; 4]) -> Pose {
    let [x, y, z, w] = lean;
    let axis = [2.0 * (x * y - w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z + w * x)];
    Pose { position: std::array::from_fn(|k| foot[k] + axis[k] * up), rotation: lean }
}

impl Space {
    /// A standing tree of this height with its foot at `foot`, `number`
    /// what [`HardContact::trees`](super::super::HardContact) calls it: a
    /// static `btCapsuleShape` of radius 0.5 whose cylinder is as high as
    /// the tree, in the default groups (`sub_1404B8970` ->
    /// `event_create_capsule_tree`, `sub_1400FDDE0`: the height at least
    /// 0.01), turned by `lean` ([`crate::forest::leans`]). Only under
    /// Bullet.
    pub fn add_tree(&mut self, foot: [f64; 3], height: f32, lean: [f64; 4], number: u32) -> Option<TreeBody> {
        let side = self.side()?;
        let middle = along(foot, f64::from(height * 0.5), lean);
        let user = GROUND_OBJECT | TREE | u64::from(number);
        Some(TreeBody(side.world.add_capsule(0.5, f64::from(height.clamp(0.01, 256000.0)), 0.0, middle, None, FRICTION, user, false)))
    }

    /// The body of a tree that is down (`sub_1404BDF30`): 2500 kg, its
    /// centre a fifth of the height over the foot, a box of 1 m by 0.95 of
    /// the height whose middle is 0.3 of it higher; damping 0.2 and 0.2.
    pub fn add_fallen_tree(&mut self, foot: [f64; 3], height: f32, lean: [f64; 4]) -> Option<TreeBody> {
        let side = self.side()?;
        let height = f64::from(height);
        let mut shape = sw_bullet::Compound::new();
        shape.add_box(Pose { position: [0.0, height * 0.3, 0.0], rotation: [0.0, 0.0, 0.0, 1.0] }, [0.5, height * 0.475, 0.5], 0);
        let body = side.world.add_compound(shape, MASS, None, along(foot, height * 0.2, lean), None, FRICTION, GROUND_OBJECT | DOWN);
        side.world.set_damping(body, 0.2, 0.2);
        side.world.activate(body);
        Some(TreeBody(body))
    }

    /// A force through the centre of a tree that is down, for the next
    /// step, which rouses it (`event_set_impulse`).
    pub fn push_tree(&mut self, tree: TreeBody, force: [f64; 3]) {
        if let Some(side) = self.side().filter(|_| force.iter().all(|v| v.is_finite())) {
            side.world.apply_force(tree.0, force, [0.0; 3]);
            side.world.activate(tree.0);
        }
    }

    pub fn remove_tree(&mut self, tree: TreeBody) {
        if let Some(side) = self.side() {
            side.world.remove_only(tree.0);
        }
    }

    /// Where the centre of a tree's body is and how fast it goes.
    pub fn tree_motion(&self, tree: TreeBody) -> Option<([f64; 3], [f64; 3])> {
        let state = self.bullet.as_deref()?.world.state(tree.0)?;
        Some((state.position, state.velocity))
    }
}
