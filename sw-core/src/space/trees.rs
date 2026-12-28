//! The trees' bodies in the world (`reference/notes/damage_weapons.md`
//! 2.12, [`crate::forest`]): the standing ones, static capsules a cell of
//! the forest at a time (`sub_1404B8970`), and the trunks of the fallen
//! (`sub_1404BDF30` -> `sub_140106DD0`).
//!
//! Under Bullet only. A standing tree has a body there while something that
//! moves is near it, and is met by every ray all the same (sw-bullet's
//! `trees.h`).

use rapier3d_f64::prelude::*;

use super::{BodyId, Space};

/// The mass of a fallen tree, whatever its size.
const TRUNK_MASS: f64 = 2500.0;
/// What a fallen tree loses of its speed and spin in a second
/// (`sub_140108710`).
const TRUNK_LOSES: f64 = 0.2;

/// What the Bullet side is asked to do (`bullet::bullet_trees`).
#[derive(Debug, Clone, Copy)]
pub(super) enum TreeOp<'a> {
    Leans(&'a [[f64; 9]; 8]),
    Add { cell: u32, at: (i32, i32), trees: &'a [[f64; 4]] },
    Remove { cell: u32 },
    Fell { cell: u32, tree: u32 },
    Trunk { handle: RigidBodyHandle, half: [f64; 3], up: f64, mass: f64 },
}

impl Space {
    /// The eight ways a tree leans ([`crate::forest::LEANS`]), before any
    /// cell is added.
    pub fn set_tree_leans(&mut self, leans: &[[f64; 9]; 8]) {
        self.bullet_trees(TreeOp::Leans(leans));
    }

    /// The trees of a cell are solid from now on: the middle of each one's
    /// capsule and the height of its cylinder, no height for one that is
    /// gone.
    pub fn add_trees(&mut self, cell: u32, at: (i32, i32), trees: &[[f64; 4]]) {
        self.bullet_trees(TreeOp::Add { cell, at, trees });
    }

    /// They no longer are.
    pub fn remove_trees(&mut self, cell: u32) {
        self.bullet_trees(TreeOp::Remove { cell });
    }

    /// One of them fell.
    pub fn remove_tree(&mut self, cell: u32, tree: u32) {
        self.bullet_trees(TreeOp::Fell { cell, tree });
    }

    /// The trees, `(cell, tree)`, the last step hit hard enough to fell: a
    /// contact point of more than 10000 N s in one sub-step
    /// (`sub_14054B7E0`). They hold nothing more in that contact, but stand
    /// until [`Space::remove_tree`].
    pub fn trees_felled(&self) -> Vec<(u32, u32)> {
        self.bullet_trees_felled()
    }

    /// How many standing trees have a body now.
    pub fn tree_bodies(&self) -> usize {
        self.bullet_tree_bodies()
    }

    /// A fallen tree's body (`sub_140106DD0`): `at` its origin, `axes` its
    /// x, y and z, `height` that of the tree (ten times its size). A
    /// compound of one box, its middle three tenths of the height over the
    /// origin, which is the mass centre all the same.
    pub fn add_trunk(&mut self, at: [f64; 3], axes: [[f64; 3]; 3], height: f32) -> BodyId {
        let half = [0.5, f64::from(height * 0.474_999_99), 0.5];
        let up = f64::from(height) * 0.3;
        let [x, y, z] = axes.map(|a| Vector::new(a[0], a[1], a[2]));
        let turn = Rotation::from_mat3(&Matrix::from_cols(x, y, z)).normalize();
        let size = half.map(|h| 2.0 * h);
        let about = |a: f64, b: f64| TRUNK_MASS / 12.0 * (a * a + b * b);
        let inertia = Vector::new(about(size[1], size[2]), about(size[0], size[2]), about(size[0], size[1]));
        let body = RigidBodyBuilder::dynamic()
            .pose(Pose::from_parts(Vector::new(at[0], at[1], at[2]), turn))
            .additional_mass_properties(MassProperties::new(Vector::ZERO, TRUNK_MASS, inertia))
            .linear_damping(super::per_second(TRUNK_LOSES))
            .angular_damping(super::per_second(TRUNK_LOSES));
        let collider = ColliderBuilder::cuboid(half[0], half[1], half[2]).translation(Vector::new(0.0, up, 0.0)).density(0.0).friction(0.5);
        let (handle, _) = self.world.insert(body, collider);
        self.bullet_trees(TreeOp::Trunk { handle, half, up, mass: TRUNK_MASS });
        self.body_seen(handle);
        BodyId(handle)
    }

    /// The box about a body, from that of its shape turned with it
    /// (`sub_1400E7D30`): wider than [`Space::bounds`], and quickly had.
    /// Nothing under rapier.
    pub fn wide_bounds(&self, body: BodyId) -> Option<([f64; 3], [f64; 3])> {
        self.bullet_wide_bounds(body)
    }
}
