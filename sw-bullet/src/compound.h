// The game's compound shape (compound.cpp, mesh.cpp): Bullet's, with beside
// it what the compound algorithms of compound.cpp and mesh.cpp keep of it.
#ifndef SW_BULLET_COMPOUND_H
#define SW_BULLET_COMPOUND_H

#include "btBulletCollisionCommon.h"
#include "BulletCollision/BroadphaseCollision/btDbvt.h"
#include "LinearMath/btAabbUtil2.h"

#include <string.h>

namespace sw_compound {

// A node of a flat tree: its box, its children's places (-1 for a leaf)
// and a leaf's child index.
struct FlatNode {
    btDbvtVolume volume;
    int child0, child1;
    int data;
};

}  // namespace sw_compound

// The game's compound: Bullet's with a dynamic AABB tree for its children
// (btCompoundShape(true), as sub_14076AB60 is called), and beside it the
// flat copy of that tree and the poses of its children.
class SwCompoundShape : public btCompoundShape {
public:
    typedef sw_compound::FlatNode FlatNode;

    SwCompoundShape() : btCompoundShape(true) {}

    // A child's world transform (the body's times the child's) and its box
    // in the world, as Bullet's compound algorithms compute them: the same
    // function of the same doubles.
    struct ChildPose {
        btTransform world;
        btVector3 aabbMin, aabbMax;
    };

    // Child `i`'s, for the body at `body`: computed once while the body's
    // transform is the same to the bit (a ship's child near the ground is
    // asked for by every sub-mesh near and again when the pairs are
    // gone through, every sub-step).
    const ChildPose& child_pose(int i, const btTransform& body) const {
        const int n = getNumChildShapes();
        if (m_pose_revision != getUpdateRevision() || m_pose.size() != n) {
            m_pose.resize(n);
            m_pose_stamp.resize(n);
            for (int k = 0; k < n; k++) m_pose_stamp[k] = 0;
            m_pose_revision = getUpdateRevision();
            m_pose_now = 0;
        }
        if (m_pose_now == 0 || !same_bits(body, m_pose_body)) {
            m_pose_body = body;
            if (++m_pose_now == 0) {
                for (int k = 0; k < n; k++) m_pose_stamp[k] = 0;
                m_pose_now = 1;
            }
        }
        ChildPose& p = m_pose[i];
        if (m_pose_stamp[i] != m_pose_now) {
            btTransform orgTrans = body;
            const btTransform& childTrans = getChildTransform(i);
            p.world = orgTrans * childTrans;
            getChildShape(i)->getAabb(p.world, p.aabbMin, p.aabbMax);
            m_pose_stamp[i] = m_pose_now;
        }
        return p;
    }

    const btAlignedObjectArray<FlatNode>& flat_tree() const {
        const btDbvt* tree = getDynamicAabbTree();
        const btDbvtNode* root = tree ? tree->m_root : 0;
        const bool same = m_flat_revision == getUpdateRevision() && m_flat_root == root &&
                          (!root || (root->volume.Mins() == m_flat_box.Mins() && root->volume.Maxs() == m_flat_box.Maxs()));
        if (!same) {
            m_flat.resize(0);
            if (root) {
                m_flat_box = root->volume;
                add(root);
            }
            m_flat_revision = getUpdateRevision();
            m_flat_root = root;
        }
        return m_flat;
    }

private:
    int add(const btDbvtNode* node) const {
        const int at = m_flat.size();
        m_flat.expand();
        m_flat[at].volume = node->volume;
        if (node->isinternal()) {
            const int c0 = add(node->childs[0]);
            const int c1 = add(node->childs[1]);
            m_flat[at].child0 = c0;
            m_flat[at].child1 = c1;
            m_flat[at].data = -1;
        } else {
            m_flat[at].child0 = -1;
            m_flat[at].child1 = -1;
            m_flat[at].data = node->dataAsInt;
        }
        return at;
    }

    static bool same_bits(const btTransform& a, const btTransform& b) {
        for (int r = 0; r < 3; r++) {
            if (memcmp(&a.getBasis()[r][0], &b.getBasis()[r][0], 3 * sizeof(btScalar)) != 0) return false;
        }
        return memcmp(&a.getOrigin()[0], &b.getOrigin()[0], 3 * sizeof(btScalar)) == 0;
    }

    mutable btAlignedObjectArray<ChildPose> m_pose;
    mutable btAlignedObjectArray<unsigned> m_pose_stamp;
    mutable unsigned m_pose_now = 0;
    mutable int m_pose_revision = -1;
    mutable btTransform m_pose_body;

    mutable btAlignedObjectArray<FlatNode> m_flat;
    mutable int m_flat_revision = -1;
    mutable const btDbvtNode* m_flat_root = 0;
    mutable btDbvtVolume m_flat_box;
};

extern bool swb_pose_memo;
// True on a thread while it collides a pair among others side by side
// (parallel.cpp): the children's poses are then computed each time
// (keeping them writes).
extern thread_local bool swb_dispatch_parallel;

// A child's world transform and box: Bullet's
//     btTransform orgTrans = wrap->getWorldTransform();
//     btTransform newChildWorldTrans = orgTrans * childTrans;
//     childShape->getAabb(newChildWorldTrans, aabbMin, aabbMax);
// kept by our compounds while the body has not moved (the same doubles),
// unless swb_pose_memo is off (swb_set_stock_mesh, for timing).
inline void child_pose(const SwCompoundShape* sw, const btCompoundShape* shape, int i, const btTransform& body, btTransform& world, btVector3& aabbMin,
                       btVector3& aabbMax) {
    if (sw && swb_pose_memo && !swb_dispatch_parallel) {
        const SwCompoundShape::ChildPose& p = sw->child_pose(i, body);
        world = p.world;
        aabbMin = p.aabbMin;
        aabbMax = p.aabbMax;
        return;
    }
    btTransform orgTrans = body;
    const btTransform& childTrans = shape->getChildTransform(i);
    world = orgTrans * childTrans;
    shape->getChildShape(i)->getAabb(world, aabbMin, aabbMax);
}

#endif
