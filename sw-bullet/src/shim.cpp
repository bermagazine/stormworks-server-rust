// A C ABI over Bullet 2.87 (double precision), with the world set up as
// the original game server sets up its own (reference/notes/
// bullet_solver.md B, physics_overview.md 1.3): nothing here changes how
// Bullet computes, it only creates, sets and reads.
//
// Conventions of the ABI:
//   pose  = 7 doubles: position x y z, rotation quaternion x y z w
//   frame = 12 doubles: origin x y z, then the frame's X, Y and Z axes
//           (each 3 doubles), in the body's own directions
//   tag   = an integer kept on a compound's child shape (its user index);
//           1 marks the ball inside a ray-cast wheel ("core"): rays pass
//           through it and its friction is CORE_FRICTION times the other's.

#include "btBulletDynamicsCommon.h"
#include "BulletCollision/CollisionDispatch/btCollisionObjectWrapper.h"
#include "BulletCollision/CollisionShapes/btTriangleShape.h"
#include "BulletCollision/CollisionDispatch/btGhostObject.h"
#include "BulletCollision/NarrowPhaseCollision/btRaycastCallback.h"
#include "LinearMath/btQuickprof.h"
#include "trees.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <algorithm>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace {

const int TAG_CORE = 1;
const double CORE_FRICTION = 0.001;
// The collision flag that asks for the contact callback below (Bullet's
// CF_CUSTOM_MATERIAL_CALLBACK).
const int CUSTOM_MATERIAL = btCollisionObject::CF_CUSTOM_MATERIAL_CALLBACK;

// What comes from clients, their vehicles and scripts may be no number or
// infinite, and one such place, speed or force goes through the contacts and
// joints into every body near it. So none gets in: what sets something leaves
// it as it is, a ray or an overlap meets nothing, and a new body or child
// stands unturned at the origin.
bool numbers(const double* v, int count) {
    for (int i = 0; i < count; i++)
        if (!isfinite(v[i])) return false;
    return true;
}
bool number(double v) { return isfinite(v); }

btTransform pose_of(const double* p) {
    btTransform t;
    t.setOrigin(numbers(p, 3) ? btVector3(p[0], p[1], p[2]) : btVector3(0, 0, 0));
    btQuaternion q(p[3], p[4], p[5], p[6]);
    // (No turn at all cannot be made one of length 1.)
    if (!(q.length2() > 0) || !number(q.length2())) q = btQuaternion::getIdentity();
    q.normalize();
    t.setRotation(q);
    return t;
}

btTransform frame_of(const double* f) {
    btTransform t;
    t.setOrigin(btVector3(f[0], f[1], f[2]));
    // Columns are the frame's axes.
    t.setBasis(btMatrix3x3(f[3], f[6], f[9], f[4], f[7], f[10], f[5], f[8], f[11]));
    return t;
}

// What a contact point gets when one side is a wheel's core: as the
// original's slippery ball (sub_1402BC300, friction 0.001 against the
// other's).
bool contact_added(btManifoldPoint& cp, const btCollisionObjectWrapper* w0, int, int, const btCollisionObjectWrapper* w1, int, int) {
    const bool core0 = w0->getCollisionShape()->getUserIndex() == TAG_CORE;
    const bool core1 = w1->getCollisionShape()->getUserIndex() == TAG_CORE;
    if (core0 || core1) {
        const double f0 = core0 ? CORE_FRICTION : w0->getCollisionObject()->getFriction();
        const double f1 = core1 ? CORE_FRICTION : w1->getCollisionObject()->getFriction();
        cp.m_combinedFriction = f0 * f1;
    }
    // The game's own callback for its tile meshes (sub_1400F3F20,
    // read_collisions.md 2.1): when the second object's shape is a
    // triangle, n = (v1 - v0) x (v2 - v0) normalised and turned by that
    // object's basis, and normalWorldOnB . n <= 0, the normal is
    // reflected: normal += -2 (normal . n) n. Nothing else is changed.
    // Only for meshes made with the oriented flag
    // (swb_world_set_oriented_ground), as the game's tiles have flags 0x28.
    if (w1->getCollisionShape()->getShapeType() == TRIANGLE_SHAPE_PROXYTYPE &&
        (w1->getCollisionObject()->getCollisionFlags() & CUSTOM_MATERIAL)) {
        const btTriangleShape* t = static_cast<const btTriangleShape*>(w1->getCollisionShape());
        btVector3 n = w1->getWorldTransform().getBasis() * (t->m_vertices1[1] - t->m_vertices1[0]).cross(t->m_vertices1[2] - t->m_vertices1[0]);
        if (n.length2() > 0) {
            n.normalize();
            const double along = cp.m_normalWorldOnB.dot(n);
            if (along <= 0) cp.m_normalWorldOnB += -2.0 * along * n;
        }
    }
    return true;
}

}  // namespace

struct SwShape {
    btCompoundShape* compound;
    std::vector<btCollisionShape*> children;
};

struct SwBody {
    btRigidBody* body;
    btCollisionShape* shape;
    std::vector<btCollisionShape*> children;
    btTriangleMesh* mesh;
};

// A static mesh's shape made ahead (swb_mesh_new).
struct SwMesh {
    btTriangleMesh* mesh;
    btBvhTriangleMeshShape* shape;
};

// btSliderConstraint with its read-backs set from the start. Bullet's
// constructor leaves m_linPos and m_angPos as the heap gave them: the first
// is set by getInfo1, in the first sub-step that solves the constraint, the
// second only with angular limits. The solver makes no use of them before
// that, but the game does: an oil rig's clamp asks where its slider is in
// the very tick it makes it. A NaN there, or a number beyond an f32, went into
// the motor's target and from it into the rod's and the world's places.
// The original reads its own record instead (J+288), written after every
// step (sub_1400F44D0) and made with 0 (sub_1400F6FE0); so 0 here.
class SwSlider : public btSliderConstraint {
public:
    SwSlider(btRigidBody& a, btRigidBody& b, const btTransform& fa, const btTransform& fb, bool linear_reference_a)
        : btSliderConstraint(a, b, fa, fb, linear_reference_a) {
        m_linPos = 0;
        m_angPos = 0;
    }
};

struct SwJoint {
    btTypedConstraint* constraint;
    int kind;  // 0 hinge, 1 slider, 2 fixed, 3 point, 4 cone twist
};

// A hard contact of one sub-step (see hard_contacts below): the strongest
// point of a pair of objects, as the original's contact callback keeps it
// (sub_1404F70F0, sub_1404F6D90).
struct SwHard {
    uint64_t user0, user1;
    int32_t step, unused;
    double impulse;
    // The point on the first object plus 0.05 of the normal, in the first
    // object's frame; the same point minus 0.05 of it in the second's.
    double local0[3], local1[3];
    double inv_mass0, inv_mass1;
};

// A rope as the original makes it: a btSoftBody of Bullet 2.87
// (BulletSoftBody/btSoftBody.cpp, linked into server64.exe; the module is
// not vendored here) cut down to what a rope of nodes, links and anchors
// uses, with the same arithmetic in the same order. Read in the original:
// btSoftBodyHelpers::CreateRope (sub_1407C99F0), the constructor's
// defaults (initDefaults sub_1407D98E0, setSolver(Positions)
// sub_1407DE090), setTotalMass (sub_1407DE7B0), predictMotion
// (sub_1407DA200), updateConstants (sub_1407E1530: resetLinkRestLengths
// sub_1407DB880, then the links' c0), addForce (sub_1407D69D0),
// appendAnchor with a local pivot (sub_1407D6C80) and the game's own rest
// length setter (sub_1407DDF30). solveConstraints, PSolve_Anchors and
// PSolve_Links are Bullet 2.87's.
//
// What a rope of the original never has is left out: faces, tetras,
// clusters, pose matching, aerodynamics (kLF = kDG = 0), velocity and
// drift solvers (viterations = diterations = 0) and contacts: the world's
// collision configuration is the plain btDefaultCollisionConfiguration
// (sub_1400F4150 makes a 0xB0-byte one, no soft-rigid algorithms), so a
// soft body there meets nothing; the solver's contact passes (RContacts,
// SContacts) have no contacts to work on.
struct SwRopeNode {
    btVector3 x, q, v, f;
    btScalar im;
};

struct SwRopeLink {
    int n0, n1;
    btScalar rl, c0, c1;
};

struct SwBody;

struct SwRopeAnchor {
    int node;
    SwBody* owner;
    btRigidBody* body;
    btVector3 local;
    btScalar influence;
    btMatrix3x3 c0;
    btVector3 c1;
    btScalar c2;
    // The game's own field after Bullet's (the anchor is 240 bytes, not
    // 208: `anchor+208`): the impulse of the last pass of PSolve_Anchors
    // (sub_1407D1A30 writes it there before applying it). A pulley weighs
    // its two ropes by it (sub_1404376F0).
    btVector3 impulse;
};

struct SwRope {
    std::vector<SwRopeNode> nodes;
    std::vector<SwRopeLink> links;
    std::vector<SwRopeAnchor> anchors;
    // btSoftBody::Config as the rope has it.
    btScalar kDP, kAHR, kLST, timescale;
    int piterations;
    // btSoftBody::m_sst.
    btScalar sdt, isdt;
    // m_bUpdateRtCst.
    bool update;
    // btSoftBodyWorldInfo: gravity and m_maxDisplacement.
    btVector3 gravity;
    btScalar max_displacement;
};

struct SwWorld;

struct SwIslands;
SwIslands* swb_islands_new();
void swb_islands_free(SwIslands* s);
bool swb_islands_solve(SwIslands* s, btDiscreteDynamicsWorld* world, const btContactSolverInfo& info);

// btSoftRigidDynamicsWorld's own steps over btDiscreteDynamicsWorld's: the
// soft bodies are moved ahead with the rigid ones (predictMotion in
// predictUnconstraintMotion), and solved after the rigid step (after the
// internal tick callback).
class SwDynamicsWorld : public btDiscreteDynamicsWorld {
public:
    SwWorld* owner;
    // For the tests: the islands solved by Bullet's own loop.
    bool stock_solver;
    SwDynamicsWorld(btDispatcher* d, btBroadphaseInterface* b, btConstraintSolver* s, btCollisionConfiguration* c)
        : btDiscreteDynamicsWorld(d, b, s, c), owner(0), stock_solver(false), islands(swb_islands_new()) {}
    virtual ~SwDynamicsWorld() { swb_islands_free(islands); }
    const btAlignedObjectArray<btRigidBody*>& moving() const { return m_nonStaticRigidBodies; }

protected:
    virtual void predictUnconstraintMotion(btScalar timeStep);
    virtual void internalSingleStepSimulation(btScalar timeStep);
    // The same results, side by side (islands.cpp).
    virtual void solveConstraints(btContactSolverInfo& info) {
        if (stock_solver || !swb_islands_solve(islands, this, info)) btDiscreteDynamicsWorld::solveConstraints(info);
    }
    // Not the original's: see fast_meet below (off unless asked for).
    virtual void integrateTransforms(btScalar timeStep);

private:
    void fast_meet(btScalar timeStep);
    SwIslands* islands;
};

struct SwSum {
    uint64_t user;
    double force[3];
    double moment[3];
};

// Which bodies and ghosts were told to pass through which. Bullet keeps the
// addresses in each object's own list and leaves them there when the other
// one is deleted: a body made later at that address would pass through too.
class SwIgnored {
public:
    void set(btCollisionObject* object, btCollisionObject* other, bool ignore) {
        object->setIgnoreCollisionCheck(other, ignore);
        if (ignore) {
            m_of[object].others.push_back(other);
            m_of[other].by.push_back(object);
        } else {
            drop(object, &Ends::others, other);
            drop(other, &Ends::by, object);
        }
    }

    // `gone` is about to be deleted.
    void forget(btCollisionObject* gone) {
        const std::unordered_map<btCollisionObject*, Ends>::iterator at = m_of.find(gone);
        if (at == m_of.end()) return;
        const Ends ends = std::move(at->second);
        m_of.erase(at);
        for (size_t i = 0; i < ends.by.size(); i++) {
            ends.by[i]->setIgnoreCollisionCheck(gone, false);
            drop(ends.by[i], &Ends::others, gone);
        }
        for (size_t i = 0; i < ends.others.size(); i++) drop(ends.others[i], &Ends::by, gone);
    }

private:
    // As often as it was told, like Bullet's own lists.
    struct Ends {
        std::vector<btCollisionObject*> others, by;
    };

    // One entry of `what` out of a list of `of`'s.
    void drop(btCollisionObject* of, std::vector<btCollisionObject*> Ends::*list, btCollisionObject* what) {
        const std::unordered_map<btCollisionObject*, Ends>::iterator at = m_of.find(of);
        if (at == m_of.end()) return;
        std::vector<btCollisionObject*>& all = at->second.*list;
        const std::vector<btCollisionObject*>::iterator found = std::find(all.begin(), all.end(), what);
        if (found == all.end()) return;
        *found = all.back();
        all.pop_back();
        if (at->second.others.empty() && at->second.by.empty()) m_of.erase(at);
    }

    std::unordered_map<btCollisionObject*, Ends> m_of;
};

struct SwWorld {
    btDefaultCollisionConfiguration* configuration;
    btCollisionDispatcher* dispatcher;
    btDbvtBroadphase* broadphase;
    btSequentialImpulseConstraintSolver* solver;
    SwDynamicsWorld* world;
    std::vector<SwRope*> ropes;
    float rate;
    int oriented;
    // The hard contacts of the last step's sub-steps, and how many
    // sub-steps it has made so far.
    std::vector<SwHard> hard;
    int substeps;
    // Fast vehicles meet (not the original's, swb_world_set_fast_contacts):
    // the least closing in a sub-step, in metres, above which two moving
    // bodies are swept against each other; 0 = off, as the original.
    double fast_threshold;
    // The bodies held back this sub-step, with their own velocities, and
    // how many times a body was held back since the world was made.
    std::vector<std::pair<btRigidBody*, std::pair<btVector3, btVector3> > > fast_held;
    long long fast_count;
    // How many pairs were looked at for it.
    long long fast_pairs;
    // For prints: every contact's impulses on each object over the last
    // step's sub-steps, and their moment about the world's origin.
    std::vector<SwSum> sums;
    // The standing trees (trees.h), and what else may touch them: the
    // ghosts of wheels and characters.
    SwTrees* trees;
    std::vector<btCollisionObject*> ghosts;
    SwIgnored ignored;
};

namespace rope {

// btSoftBodyInternals.h.
btMatrix3x3 diagonal(btScalar x) {
    btMatrix3x3 m;
    m[0] = btVector3(x, 0, 0);
    m[1] = btVector3(0, x, 0);
    m[2] = btVector3(0, 0, x);
    return m;
}

btMatrix3x3 add(const btMatrix3x3& a, const btMatrix3x3& b) {
    btMatrix3x3 r;
    for (int i = 0; i < 3; ++i) r[i] = a[i] + b[i];
    return r;
}

btMatrix3x3 sub(const btMatrix3x3& a, const btMatrix3x3& b) {
    btMatrix3x3 r;
    for (int i = 0; i < 3; ++i) r[i] = a[i] - b[i];
    return r;
}

btMatrix3x3 cross(const btVector3& v) {
    btMatrix3x3 m;
    m[0] = btVector3(0, -v.z(), +v.y());
    m[1] = btVector3(+v.z(), 0, -v.x());
    m[2] = btVector3(-v.y(), +v.x(), 0);
    return m;
}

btMatrix3x3 mass_matrix(btScalar im, const btMatrix3x3& iwi, const btVector3& r) {
    const btMatrix3x3 cr = cross(r);
    return sub(diagonal(im), cr * iwi * cr);
}

btMatrix3x3 impulse_matrix(btScalar dt, btScalar ima, btScalar imb, const btMatrix3x3& iwi, const btVector3& r) {
    return diagonal(1 / dt) * add(diagonal(ima), mass_matrix(imb, iwi, r)).inverse();
}

// btSoftBody::predictMotion (sub_1407DA200): constants when due, gravity,
// the nodes' forces, integration.
void predict(SwRope* r, btScalar dt) {
    if (r->update) {
        r->update = false;
        // updateConstants: resetLinkRestLengths (sub_1407DB880), then
        // updateLinkConstants; updateArea leaves no mark on a rope.
        for (size_t i = 0; i < r->links.size(); ++i) {
            SwRopeLink& l = r->links[i];
            const btVector3 d = r->nodes[l.n0].x - r->nodes[l.n1].x;
            const btScalar len2 = d.length2();
            l.rl = btSqrt(len2);
            l.c1 = len2;
        }
        for (size_t i = 0; i < r->links.size(); ++i) {
            SwRopeLink& l = r->links[i];
            l.c0 = (r->nodes[l.n1].im + r->nodes[l.n0].im) / r->kLST;
        }
    }
    r->sdt = dt * r->timescale;
    r->isdt = 1 / r->sdt;
    // addVelocity(gravity * sdt): nodes of no mass are left.
    const btVector3 g = r->gravity * r->sdt;
    for (size_t i = 0; i < r->nodes.size(); ++i) {
        if (r->nodes[i].im > 0) r->nodes[i].v += g;
    }
    // applyForces: nothing with kLF = kDG = kPR = kVC = 0.
    for (size_t i = 0; i < r->nodes.size(); ++i) {
        SwRopeNode& n = r->nodes[i];
        n.q = n.x;
        btVector3 dv = n.f * n.im * r->sdt;
        const btScalar clamp = r->max_displacement / r->sdt;
        for (int c = 0; c < 3; ++c) {
            if (dv[c] > clamp) dv[c] = clamp;
            if (dv[c] < -clamp) dv[c] = -clamp;
        }
        n.v += dv;
        n.x += n.v * r->sdt;
        n.f = btVector3(0, 0, 0);
    }
}

// btSoftBody::PSolve_Anchors.
void solve_anchors(SwRope* r, btScalar kst) {
    const btScalar kAHR = r->kAHR * kst;
    const btScalar dt = r->sdt;
    for (size_t i = 0; i < r->anchors.size(); ++i) {
        SwRopeAnchor& a = r->anchors[i];
        const btTransform& t = a.body->getWorldTransform();
        SwRopeNode& n = r->nodes[a.node];
        const btVector3 wa = t * a.local;
        const btVector3 va = a.body->getVelocityInLocalPoint(a.c1) * dt;
        const btVector3 vb = n.x - n.q;
        const btVector3 vr = (va - vb) + (wa - n.x) * kAHR;
        const btVector3 impulse = a.c0 * vr * a.influence;
        if (!number(impulse.length2())) continue;
        a.impulse = impulse;
        n.x += impulse * a.c2;
        a.body->applyImpulse(-impulse, a.c1);
    }
}

// btSoftBody::PSolve_Links.
void solve_links(SwRope* r, btScalar kst) {
    for (size_t i = 0; i < r->links.size(); ++i) {
        SwRopeLink& l = r->links[i];
        if (l.c0 > 0) {
            SwRopeNode& a = r->nodes[l.n0];
            SwRopeNode& b = r->nodes[l.n1];
            const btVector3 del = b.x - a.x;
            const btScalar len = del.length2();
            if (l.c1 + len > SIMD_EPSILON) {
                const btScalar k = ((l.c1 - len) / (l.c0 * (l.c1 + len))) * kst;
                a.x -= del * (k * a.im);
                b.x += del * (k * b.im);
            }
        }
    }
}

// btSoftBody::solveConstraints with the position solver's sequence
// (Anchors, RContacts, SContacts, Linear); the contact passes have
// nothing to do.
void solve(SwRope* r) {
    for (size_t i = 0; i < r->anchors.size(); ++i) {
        SwRopeAnchor& a = r->anchors[i];
        const btVector3 ra = a.body->getWorldTransform().getBasis() * a.local;
        a.c0 = impulse_matrix(r->sdt, r->nodes[a.node].im, a.body->getInvMass(), a.body->getInvInertiaTensorWorld(), ra);
        a.c1 = ra;
        a.c2 = r->sdt * r->nodes[a.node].im;
        a.body->activate();
    }
    if (r->piterations > 0) {
        for (int s = 0; s < r->piterations; ++s) {
            solve_anchors(r, 1);
            solve_links(r, 1);
        }
        const btScalar vc = r->isdt * (1 - r->kDP);
        for (size_t i = 0; i < r->nodes.size(); ++i) {
            SwRopeNode& n = r->nodes[i];
            n.v = (n.x - n.q) * vc;
            n.f = btVector3(0, 0, 0);
        }
    }
}

}  // namespace rope

// btSoftRigidDynamicsWorld::predictUnconstraintMotion: the soft body
// solver is given the sub-step as a float.
void SwDynamicsWorld::predictUnconstraintMotion(btScalar timeStep) {
    btDiscreteDynamicsWorld::predictUnconstraintMotion(timeStep);
    if (!owner) return;
    const float step = float(timeStep);
    for (size_t i = 0; i < owner->ropes.size(); ++i) rope::predict(owner->ropes[i], step);
}

// btSoftRigidDynamicsWorld::internalSingleStepSimulation: the rigid step
// (with its tick callback), then the soft bodies' constraints; their self
// collisions and integrateMotion (normals) leave no mark on a rope.
void SwDynamicsWorld::internalSingleStepSimulation(btScalar timeStep) {
    btDiscreteDynamicsWorld::internalSingleStepSimulation(timeStep);
    if (!owner) return;
    for (size_t i = 0; i < owner->ropes.size(); ++i) rope::solve(owner->ropes[i]);
}

// ---------------------------------------------------------------------------
// Fast vehicles meet: NOT the original's behaviour, off unless
// swb_world_set_fast_contacts is given a threshold (reference/notes/
// fast_crossing.md).
//
// The original finds contacts only between the poses at the ends of its
// sub-steps (Bullet's discrete collision detection; it gives no vehicle
// body CCD, and Bullet 2.87's CCD would skip a compound: integrateTransforms
// asks isConvex()). Two small vehicles closing faster than about their
// cross-section in a sub-step mostly either jump past each other or are
// found deep inside each other, where the least overlap is sideways and the
// solver separates them by split impulse alone: no impulse, no damage
// (sub_1404F70F0) and no change of speed for a warhead (sub_140339C20).
//
// With a threshold, before the bodies are moved at the end of a sub-step,
// every pair of moving bodies whose closing in this sub-step is above it is
// swept against each other along their relative motion (the one of fewer
// children cast, child by child, against the other where it stands: the
// same btContinuousConvexCollision as Bullet's own CCD sweep, but between
// two moving bodies, which Bullet's CCD does not do). When they would
// meet within the sub-step, both are moved only that share of it (plus
// HOLD_INTO metres of closing, so that the box-box test of the next
// sub-step finds them just overlapping); their velocities are kept. The
// next sub-step then meets them face to face as a slow pair would be met:
// the solver's real impulse, the contact callback's damage and the warhead's
// sensor follow by the original's own code. Rotation over the sub-step is
// left out of the sweep, as in Bullet's CCD.
//
// Bodies that constraints join, directly or through others (one vehicle's
// bodies, a hardpoint's part and its carrier), are not swept against each
// other: their relative motion is the joints' shaking and turning, not an
// approach, and holding one of them back a share of the sub-step tore at
// the joints - a plane's rockets ran ahead of it and into it.

namespace fast {

// Groups of the bodies constraints join (a union-find); a static or
// kinematic body joins nothing.
struct Joined {
    std::unordered_map<const btCollisionObject*, const btCollisionObject*> up;
    const btCollisionObject* root(const btCollisionObject* b) {
        const btCollisionObject* r = b;
        for (;;) {
            std::unordered_map<const btCollisionObject*, const btCollisionObject*>::const_iterator it = up.find(r);
            if (it == up.end()) break;
            r = it->second;
        }
        // Every body on the way straight to the root.
        while (b != r) {
            std::unordered_map<const btCollisionObject*, const btCollisionObject*>::iterator it = up.find(b);
            b = it->second;
            it->second = r;
        }
        return r;
    }
    void join(const btRigidBody* a, const btRigidBody* b) {
        if (a->isStaticOrKinematicObject() || b->isStaticOrKinematicObject()) return;
        const btCollisionObject* ra = root(a);
        const btCollisionObject* rb = root(b);
        if (ra != rb) up[ra] = rb;
    }
};

// How far into each other a held-back pair is let come (m): above the
// box-box test's zero, below the split impulse's 0.04.
const btScalar HOLD_INTO = 0.02;

struct Sweep : public btCollisionWorld::ClosestConvexResultCallback {
    btVector3 motion;
    Sweep(const btVector3& from, const btVector3& to) : btCollisionWorld::ClosestConvexResultCallback(from, to), motion(to - from) {}
    virtual btScalar addSingleResult(btCollisionWorld::LocalConvexResult& r, bool normalInWorldSpace) {
        btVector3 n = normalInWorldSpace ? r.m_hitNormalLocal : r.m_hitCollisionObject->getWorldTransform().getBasis() * r.m_hitNormalLocal;
        // Moving apart, or touching already: the discrete test's (as
        // btClosestNotMeConvexResultCallback with no allowed penetration).
        if (n.dot(motion) >= 0 || r.m_hitFraction <= 0) return 1;
        return btCollisionWorld::ClosestConvexResultCallback::addSingleResult(r, normalInWorldSpace);
    }
};

// What the broadphase has in a box, and what of the moving ones' tree.
struct Gather : public btBroadphaseAabbCallback, public btDbvt::ICollide {
    std::vector<btRigidBody*> found;
    virtual bool process(const btBroadphaseProxy* proxy) {
        btRigidBody* b = btRigidBody::upcast(static_cast<btCollisionObject*>(proxy->m_clientObject));
        if (b) found.push_back(b);
        return true;
    }
    void Process(const btDbvtNode* leaf) { found.push_back(static_cast<btRigidBody*>(leaf->data)); }
};

// A body that goes farther than this in a sub-step (6 km/s at 60 of them a
// second) is left to the discrete test: nothing that flies in the air is so
// fast, only what was thrown out of the world.
const btScalar FARTHEST = 100;

// The work of a sub-step: how many pairs are looked at, and how many children
// are cast. Hundreds of missiles, planes and pieces of wrecks about each other
// need a few thousand of either; a heap of bodies thrown through each other
// has as many pairs as the square of them. What is left when either is used
// up meets as the original's bodies do. At first nobody (the owner of a body,
// swb_body_owner, or the vehicle it is of) gets more than an EACH of it, so
// that one heap does not use up what the others need.
const size_t MOST_PAIRS = 40000;
const size_t MOST_CASTS = 4000;
const size_t EACH = 8;

int children(const btCollisionObject* o) {
    const btCollisionShape* s = o->getCollisionShape();
    return s->isCompound() ? static_cast<const btCompoundShape*>(s)->getNumChildShapes() : 1;
}

bool overlap(const btVector3& a0, const btVector3& a1, const btVector3& b0, const btVector3& b1) {
    for (int k = 0; k < 3; k++)
        if (a0[k] > b1[k] || b0[k] > a1[k]) return false;
    return true;
}

// The share of `motion` that `mover` (its pose now) travels before it
// meets `target` where that stands; 1 when it does not. `casts` counts its
// children cast, and a hundred only looked at as one.
btScalar meet(btCollisionObject* mover, btCollisionObject* target, const btVector3& motion, size_t& casts) {
    btVector3 tmin, tmax;
    target->getCollisionShape()->getAabb(target->getWorldTransform(), tmin, tmax);
    btScalar best = 1;
    const btCollisionShape* s = mover->getCollisionShape();
    const btTransform& t = mover->getWorldTransform();
    const int n = children(mover);
    casts += n / 100;
    for (int i = 0; i < n; i++) {
        const btCollisionShape* c = s;
        btTransform from = t;
        if (s->isCompound()) {
            const btCompoundShape* compound = static_cast<const btCompoundShape*>(s);
            c = compound->getChildShape(i);
            from = t * compound->getChildTransform(i);
        }
        if (!c->isConvex()) continue;
        btVector3 lo, hi;
        c->getAabb(from, lo, hi);
        btVector3 slo = lo, shi = hi;
        slo.setMin(lo + motion);
        shi.setMax(hi + motion);
        if (!overlap(slo, shi, tmin, tmax)) continue;
        casts++;
        btTransform to = from;
        to.setOrigin(from.getOrigin() + motion);
        Sweep sweep(from.getOrigin(), to.getOrigin());
        sweep.m_closestHitFraction = best;
        btCollisionWorld::objectQuerySingle(static_cast<const btConvexShape*>(c), from, to, target, target->getCollisionShape(), target->getWorldTransform(), sweep, 0);
        if (sweep.hasHit() && sweep.m_closestHitFraction < best) best = sweep.m_closestHitFraction;
    }
    return best;
}

}  // namespace fast

// Which pairs are looked at: a body moving by more than half the threshold
// (`moving`) and one that does not, of which the broadphase knows where it
// stands; or two of `moving`, whose boxes over the sub-step overlap - found in
// a tree of those boxes, so that each body reaches as far as itself goes and
// not as far as the fastest one does.
void SwDynamicsWorld::fast_meet(btScalar h) {
    SwWorld* w = owner;
    w->fast_held.clear();
    const btScalar threshold = w->fast_threshold;
    struct Moving {
        btRigidBody* body;
        btVector3 lo, hi;    // its box
        btVector3 slo, shi;  // and over the sub-step
    };
    std::vector<Moving> moving;
    for (int i = 0; i < m_nonStaticRigidBodies.size(); i++) {
        btRigidBody* b = m_nonStaticRigidBodies[i];
        if (!b->isActive() || b->isStaticOrKinematicObject() || !b->hasContactResponse() || !b->getBroadphaseHandle()) continue;
        const btVector3 d = b->getLinearVelocity() * h;
        const btScalar length = d.length();
        if (!(length * 2 > threshold) || !(length < fast::FARTHEST)) continue;
        Moving m;
        m.body = b;
        b->getAabb(m.lo, m.hi);
        m.slo = m.lo;
        m.shi = m.hi;
        m.slo.setMin(m.lo + d);
        m.shi.setMax(m.hi + d);
        moving.push_back(m);
    }
    if (moving.empty()) return;
    fast::Joined joined;
    for (int i = 0; i < getNumConstraints(); i++) {
        btTypedConstraint* c = getConstraint(i);
        if (c->isEnabled()) joined.join(&c->getRigidBodyA(), &c->getRigidBodyB());
    }
    // Their places in `moving`: of a pair of two the earlier one asks.
    std::unordered_map<const btRigidBody*, size_t> place;
    btDbvt sweeps;
    // For the rounding of the two sums above.
    const btVector3 spare(0.01, 0.01, 0.01);
    for (size_t i = 0; i < moving.size(); i++) {
        place[moving[i].body] = i;
        sweeps.insert(btDbvtVolume::FromMM(moving[i].slo - spare, moving[i].shi + spare), moving[i].body);
    }
    const btVector3 reach = btVector3(threshold, threshold, threshold) * 0.5 + spare;
    fast::Gather near;
    size_t pairs = 0, casts = 0;
    // The least share for each group of joined bodies: a body held back holds
    // back every body joined to it, directly or through others, by the same
    // share: the vehicle moves as one, and its joints are not torn by one grid
    // left behind (a fast plane's outer grid meeting a missile stopped metres
    // short of the rest of it).
    std::unordered_map<const btCollisionObject*, btScalar> share;
    struct Used {
        size_t pairs = 0, casts = 0;
    };
    std::unordered_map<uint64_t, Used> used;
    // Those whose owner had his part: which, and from which of its pairs on.
    std::vector<std::pair<size_t, size_t> > later;
    size_t more = 0;
    for (size_t t = 0; t < moving.size() + later.size() && pairs < fast::MOST_PAIRS && casts < fast::MOST_CASTS; t++) {
        const bool first = t < moving.size();
        const size_t i = first ? t : later[more].first, from = first ? 0 : later[more++].second;
        btRigidBody* a = moving[i].body;
        const int owner = a->getUserIndex2();
        Used& mine = used[owner > 0 ? (uint64_t)owner : (uint64_t)(uintptr_t)joined.root(a)];
        const size_t my_casts = first ? fast::MOST_CASTS / fast::EACH : fast::MOST_CASTS;
        if (first && (mine.pairs >= fast::MOST_PAIRS / fast::EACH || mine.casts >= my_casts)) {
            later.push_back(std::make_pair(i, (size_t)0));
            continue;
        }
        const btVector3 &lo = moving[i].lo, &hi = moving[i].hi;
        near.found.clear();
        getBroadphase()->aabbTest(moving[i].slo - reach, moving[i].shi + reach, near);
        const size_t standing = near.found.size();
        sweeps.collideTV(sweeps.m_root, btDbvtVolume::FromMM(moving[i].slo, moving[i].shi), near);
        if (!from) {
            pairs += near.found.size();
            mine.pairs += near.found.size();
        }
        for (size_t k = from; k < near.found.size() && casts < fast::MOST_CASTS; k++) {
            if (first && mine.casts >= my_casts) {
                later.push_back(std::make_pair(i, k));
                break;
            }
            btRigidBody* b = near.found[k];
            if (b == a || b->isStaticOrKinematicObject() || !b->hasContactResponse()) continue;
            const std::unordered_map<const btRigidBody*, size_t>::const_iterator at = place.find(b);
            if (k < standing ? at != place.end() : at->second < i) continue;
            const btVector3 d = (a->getLinearVelocity() - b->getLinearVelocity()) * h;
            const btScalar length = d.length();
            if (!(length > threshold) || !(length < 2 * fast::FARTHEST)) continue;
            btVector3 blo, bhi;
            b->getAabb(blo, bhi);
            btVector3 alo = lo, ahi = hi;
            alo.setMin(lo + d);
            ahi.setMax(hi + d);
            if (!fast::overlap(alo, ahi, blo, bhi)) continue;
            const btBroadphaseProxy* pa = a->getBroadphaseHandle();
            const btBroadphaseProxy* pb = b->getBroadphaseHandle();
            if (!pb || !(pa->m_collisionFilterGroup & pb->m_collisionFilterMask) || !(pb->m_collisionFilterGroup & pa->m_collisionFilterMask)) continue;
            // Joined with nocollide, both asleep: as the dispatcher decides.
            if (!getDispatcher()->needsCollision(a, b)) continue;
            if (!joined.up.empty() && joined.root(a) == joined.root(b)) continue;
            const bool a_casts = fast::children(a) <= fast::children(b);
            size_t spent = 0;
            const btScalar toi = a_casts ? fast::meet(a, b, d, spent) : fast::meet(b, a, -d, spent);
            mine.casts += spent;
            casts += btMin(spent, my_casts);
            if (!(toi > 0) || !(toi < 1)) continue;
            const btScalar f = toi + fast::HOLD_INTO / length;
            if (!(f < 1)) continue;
            btRigidBody* both[2] = {a, b};
            for (int s = 0; s < 2; s++) {
                btScalar& held = share.insert(std::make_pair(joined.root(both[s]), f)).first->second;
                if (f < held) held = f;
            }
        }
    }
    w->fast_pairs += pairs;
    if (share.empty()) return;
    for (int i = 0; i < m_nonStaticRigidBodies.size(); i++) {
        btRigidBody* b = m_nonStaticRigidBodies[i];
        if (b->isStaticOrKinematicObject()) continue;
        const std::unordered_map<const btCollisionObject*, btScalar>::const_iterator it = share.find(joined.root(b));
        if (it == share.end()) continue;
        w->fast_held.push_back(std::make_pair(b, std::make_pair(b->getLinearVelocity(), b->getAngularVelocity())));
        b->setLinearVelocity(b->getLinearVelocity() * it->second);
        b->setAngularVelocity(b->getAngularVelocity() * it->second);
        w->fast_count++;
    }
}

// Above this (squared) a speed is none: only a joint or a contact whose own
// numbers went wild leaves such a one behind.
static const btScalar WILD = 1e100;

void SwDynamicsWorld::integrateTransforms(btScalar timeStep) {
    // A place that is no number would take the body, and what touches it, out
    // of the world for good: here it is stopped instead.
    for (int i = 0; i < m_nonStaticRigidBodies.size(); i++) {
        btRigidBody* b = m_nonStaticRigidBodies[i];
        if (b->getLinearVelocity().length2() + b->getAngularVelocity().length2() < WILD) continue;
        b->setLinearVelocity(btVector3(0, 0, 0));
        b->setAngularVelocity(btVector3(0, 0, 0));
        b->clearForces();
    }
    const bool on = owner && owner->fast_threshold > 0;
    if (on) {
        CProfileSample zone("fast vehicles meet");
        fast_meet(timeStep);
    }
    btDiscreteDynamicsWorld::integrateTransforms(timeStep);
    if (on) {
        // Their own velocities back: only the move was held back.
        for (size_t e = 0; e < owner->fast_held.size(); e++) {
            btRigidBody* b = owner->fast_held[e].first;
            b->setLinearVelocity(owner->fast_held[e].second.first);
            b->setAngularVelocity(owner->fast_held[e].second.second);
        }
        owner->fast_held.clear();
    }
}

namespace {

// The impulse (N s) above which a point counts (sub_1404F70F0, 500.0).
const double HARD_IMPULSE = 500.0;
// How far along the normal the point is moved into each side
// (sub_1404F7A90, 0.05).
const double INTO = 0.05;
// The impulse of one point that fells a tree (v1.15.33 sub_14054B7E0).
const double FELLING = 10000.0;

// A tree of the pair hit hard enough falls (v1.15.33 sub_14054B7E0): the
// manifold is emptied and loses its two bodies, so that it neither holds nor
// harms anything for the rest of the step (Bullet's islands pass over it);
// those of the other's further shapes stay. The tree's own body goes before
// the next step (SwTrees::remove).
bool fells(SwWorld* w, btDispatcher* d, btPersistentManifold* m) {
    const uint64_t u0 = (uint64_t)(uintptr_t)m->getBody0()->getUserPointer();
    const uint64_t u1 = (uint64_t)(uintptr_t)m->getBody1()->getUserPointer();
    if (!sw_is_tree(u0) && !sw_is_tree(u1)) return false;
    for (int k = 0; k < m->getNumContacts(); k++) {
        if (!(m->getContactPoint(k).getAppliedImpulse() > FELLING)) continue;
        const uint64_t tree = sw_is_tree(u0) ? u0 : u1;
        bool known = false;
        for (size_t i = 0; i < w->trees->felled.size(); i++) known = known || w->trees->felled[i] == tree;
        if (!known) w->trees->felled.push_back(tree);
        d->clearManifold(m);
        m->setBodies(0, 0);
        return true;
    }
    return false;
}

// What fells left behind.
bool nobody(const btPersistentManifold* m) { return !m->getBody0() || !m->getBody1(); }

double inverse_mass(const btCollisionObject* o) {
    const btRigidBody* b = btRigidBody::upcast(o);
    return b ? b->getInvMass() : 0.0;
}

// The kind of a shape for the profile's zones below.
int shape_kind(const btCollisionObject* o) {
    const int t = o->getCollisionShape()->getShapeType();
    if (t == COMPOUND_SHAPE_PROXYTYPE) return 0;
    if (t < CONCAVE_SHAPES_START_HERE) return 1;
    if (t == TRIANGLE_MESH_SHAPE_PROXYTYPE || t == SCALED_TRIANGLE_MESH_SHAPE_PROXYTYPE) return 2;
    return 3;
}

// The original's near callback (sub_1400F3F10, set at dispatcher+48 by
// sub_1400F4150) is a jump to Bullet's defaultNearCallback; so is this
// one, inside a zone of Bullet's profile named by the kinds of the two
// shapes (two empty calls while the profile is off, prof.cpp).
void near_callback(btBroadphasePair& pair, btCollisionDispatcher& dispatcher, const btDispatcherInfo& info) {
    static const char* const zones[4][4] = {
        {"pair compound-compound", "pair compound-convex", "pair compound-mesh", "pair compound-other"},
        {"pair compound-convex", "pair convex-convex", "pair convex-mesh", "pair convex-other"},
        {"pair compound-mesh", "pair convex-mesh", "pair mesh-mesh", "pair mesh-other"},
        {"pair compound-other", "pair convex-other", "pair mesh-other", "pair other-other"},
    };
    const int k0 = shape_kind(static_cast<btCollisionObject*>(pair.m_pProxy0->m_clientObject));
    const int k1 = shape_kind(static_cast<btCollisionObject*>(pair.m_pProxy1->m_clientObject));
    CProfileSample zone(zones[k0][k1]);
    // btCollisionDispatcher::defaultNearCallback, but that the contacts'
    // shape identifiers start at 0: Bullet's btManifoldResult leaves them
    // unset (only DEBUG_PART_INDEX sets them, to -1), so a side no algorithm
    // names (a body that is not a compound) got whatever its stack held -
    // 0 on the stepping thread, something else on parallel.cpp's threads.
    btCollisionObject* colObj0 = (btCollisionObject*)pair.m_pProxy0->m_clientObject;
    btCollisionObject* colObj1 = (btCollisionObject*)pair.m_pProxy1->m_clientObject;

    if (dispatcher.needsCollision(colObj0, colObj1)) {
        btCollisionObjectWrapper obj0Wrap(0, colObj0->getCollisionShape(), colObj0, colObj0->getWorldTransform(), -1, -1);
        btCollisionObjectWrapper obj1Wrap(0, colObj1->getCollisionShape(), colObj1, colObj1->getWorldTransform(), -1, -1);

        // dispatcher will keep algorithms persistent in the collision pair
        if (!pair.m_algorithm) {
            pair.m_algorithm = dispatcher.findAlgorithm(&obj0Wrap, &obj1Wrap, 0, BT_CONTACT_POINT_ALGORITHMS);
        }

        if (pair.m_algorithm) {
            btManifoldResult contactPointResult(&obj0Wrap, &obj1Wrap);
            contactPointResult.setShapeIdentifiersA(0, 0);
            contactPointResult.setShapeIdentifiersB(0, 0);

            if (info.m_dispatchFunc == btDispatcherInfo::DISPATCH_DISCRETE) {
                // discrete collision detection query
                pair.m_algorithm->processCollision(&obj0Wrap, &obj1Wrap, info, &contactPointResult);
            } else {
                // continuous collision detection query, time of impact (toi)
                btScalar toi = pair.m_algorithm->calculateTimeOfImpact(colObj0, colObj1, info, &contactPointResult);
                if (info.m_timeOfImpact > toi) info.m_timeOfImpact = toi;
            }
        }
    }
}

// After each sub-step (Bullet's internal tick callback, as the original's
// sub_1404F70F0 is installed): every contact point whose applied impulse
// is above HARD_IMPULSE, the strongest kept for each pair of objects.
// Whether the contact sums below are kept (for prints; off in a server).
static bool g_sum_contacts = false;

static void add_sum(SwWorld* w, uint64_t user, const btVector3& impulse, const btVector3& at) {
    SwSum* s = 0;
    for (size_t e = 0; e < w->sums.size(); e++)
        if (w->sums[e].user == user) s = &w->sums[e];
    if (!s) {
        w->sums.push_back(SwSum());
        s = &w->sums.back();
        s->user = user;
        for (int e = 0; e < 3; e++) s->force[e] = s->moment[e] = 0;
    }
    const btVector3 m = at.cross(impulse);
    for (int e = 0; e < 3; e++) {
        s->force[e] += impulse[e];
        s->moment[e] += m[e];
    }
}

// Diagnostics: `SW_SUBSTEP_TRACE=from,to` prints, for the sub-steps from..to
// counted over the process (all worlds: run one scenario), every dynamic
// body's pose and velocities and every contact point (children, place on
// A, normal, distance, normal and friction impulses, life, the manifold's
// breaking threshold) as the sub-step left them.
void substep_trace(btDynamicsWorld* world) {
    static long long count = 0;
    static long long from = -1, to = -1;
    static bool read = false;
    if (!read) {
        read = true;
        if (const char* v = getenv("SW_SUBSTEP_TRACE")) sscanf(v, "%lld,%lld", &from, &to);
    }
    const long long n = count++;
    if (from < 0 || n < from || n > to) return;
    btCollisionObjectArray& all = world->getCollisionObjectArray();
    for (int i = 0; i < all.size(); i++) {
        btRigidBody* b = btRigidBody::upcast(all[i]);
        if (!b || b->isStaticOrKinematicObject()) continue;
        const btTransform& t = b->getWorldTransform();
        const btQuaternion q = t.getRotation();
        const btVector3 v = b->getLinearVelocity(), a = b->getAngularVelocity();
        fprintf(stderr, "substep %lld body %llx m %.3f at %.5f %.5f %.5f q %.6f %.6f %.6f %.6f v %.4f %.4f %.4f w %.4f %.4f %.4f\n", n,
                (unsigned long long)(uintptr_t)b->getUserPointer(), b->getInvMass() > 0 ? 1.0 / b->getInvMass() : 0.0, t.getOrigin().x(),
                t.getOrigin().y(), t.getOrigin().z(), q.x(), q.y(), q.z(), q.w(), v.x(), v.y(), v.z(), a.x(), a.y(), a.z());
    }
    btDispatcher* d = world->getDispatcher();
    for (int i = 0; i < d->getNumManifolds(); i++) {
        const btPersistentManifold* m = d->getManifoldByIndexInternal(i);
        if (nobody(m) || !m->getBody0()->hasContactResponse() || !m->getBody1()->hasContactResponse()) continue;
        for (int k = 0; k < m->getNumContacts(); k++) {
            const btManifoldPoint& p = m->getContactPoint(k);
            const btVector3 a = p.getPositionWorldOnA(), nn = p.m_normalWorldOnB, la = p.m_localPointA;
            fprintf(stderr, "substep %lld contact %d.%d %llx/%llx child %d/%d part %d/%d at %.4f %.4f %.4f local %.4f %.4f %.4f n %.4f %.4f %.4f d %.5f j %.3f f %.3f %.3f dir %.3f %.3f %.3f life %d thr %.5f\n", n, i, k,
                    (unsigned long long)(uintptr_t)m->getBody0()->getUserPointer(), (unsigned long long)(uintptr_t)m->getBody1()->getUserPointer(), p.m_index0, p.m_index1,
                    p.m_partId0, p.m_partId1, a.x(), a.y(), a.z(), la.x(), la.y(), la.z(), nn.x(), nn.y(), nn.z(), p.getDistance(), p.getAppliedImpulse(),
                    p.m_appliedImpulseLateral1, p.m_appliedImpulseLateral2, p.m_lateralFrictionDir1.x(), p.m_lateralFrictionDir1.y(), p.m_lateralFrictionDir1.z(), p.getLifeTime(), m->getContactBreakingThreshold());
        }
    }
}

void hard_contacts(btDynamicsWorld* world, btScalar) {
    substep_trace(world);
    SwWorld* w = static_cast<SwWorld*>(world->getWorldUserInfo());
    if (!w) return;
    if (g_sum_contacts) {
        btDispatcher* d = world->getDispatcher();
        for (int i = 0; i < d->getNumManifolds(); i++) {
            const btPersistentManifold* m = d->getManifoldByIndexInternal(i);
            if (nobody(m) || !m->getBody0()->hasContactResponse() || !m->getBody1()->hasContactResponse()) continue;
            const uint64_t u0 = (uint64_t)(uintptr_t)m->getBody0()->getUserPointer();
            const uint64_t u1 = (uint64_t)(uintptr_t)m->getBody1()->getUserPointer();
            for (int k = 0; k < m->getNumContacts(); k++) {
                const btManifoldPoint& p = m->getContactPoint(k);
                const btVector3 on0 = p.m_normalWorldOnB * p.getAppliedImpulse() + p.m_lateralFrictionDir1 * p.m_appliedImpulseLateral1 + p.m_lateralFrictionDir2 * p.m_appliedImpulseLateral2;
                add_sum(w, u0, on0, p.getPositionWorldOnA());
                add_sum(w, u1, -on0, p.getPositionWorldOnB());
            }
        }
    }
    const size_t start = w->hard.size();
    btDispatcher* d = world->getDispatcher();
    for (int i = 0; i < d->getNumManifolds(); i++) {
        btPersistentManifold* m = d->getManifoldByIndexInternal(i);
        if (nobody(m) || fells(w, d, m)) continue;
        const btCollisionObject* o0 = m->getBody0();
        const btCollisionObject* o1 = m->getBody1();
        const uint64_t u0 = (uint64_t)(uintptr_t)o0->getUserPointer();
        const uint64_t u1 = (uint64_t)(uintptr_t)o1->getUserPointer();
        for (int k = 0; k < m->getNumContacts(); k++) {
            const btManifoldPoint& p = m->getContactPoint(k);
            const double j = p.getAppliedImpulse();
            if (!(j > HARD_IMPULSE)) continue;
            SwHard* kept = 0;
            for (size_t e = start; e < w->hard.size(); e++) {
                SwHard& h = w->hard[e];
                if ((h.user0 == u0 && h.user1 == u1) || (h.user0 == u1 && h.user1 == u0)) kept = &h;
            }
            if (kept && !(j > kept->impulse)) continue;
            if (!kept) {
                w->hard.push_back(SwHard());
                kept = &w->hard.back();
            }
            const btVector3 n = p.m_normalWorldOnB;
            const btVector3 a = p.getPositionWorldOnA();
            const btVector3 l0 = o0->getWorldTransform().invXform(a + INTO * n);
            const btVector3 l1 = o1->getWorldTransform().invXform(a - INTO * n);
            kept->user0 = u0;
            kept->user1 = u1;
            kept->step = w->substeps;
            kept->unused = 0;
            kept->impulse = j;
            for (int e = 0; e < 3; e++) {
                kept->local0[e] = l0[e];
                kept->local1[e] = l1[e];
            }
            kept->inv_mass0 = inverse_mass(o0);
            kept->inv_mass1 = inverse_mass(o1);
        }
    }
    w->substeps++;
}

}  // namespace

// What the broadphase has paired with a body is forgotten (with the
// manifolds), so that a change of who collides with whom holds from the
// next step; the original does it before it adds a constraint
// (sub_1400F73C0).
static void clean_pairs(SwWorld* w, btCollisionObject* o) {
    btBroadphaseProxy* p = o->getBroadphaseHandle();
    if (p) w->world->getBroadphase()->getOverlappingPairCache()->cleanProxyFromPairs(p, w->world->getDispatcher());
}


struct SwContact {
    uint64_t user0, user1;
    int32_t child0, child1;
    double a[3], b[3], local_a[3], local_b[3], normal[3];
    double distance, impulse;
    // The friction impulse on A: both lateral rows along their directions.
    double friction[3];
};

// btCollisionWorld::rayTest as Bullet 2.87 has it (its btSingleRayCallback,
// and btDbvtBroadphase::rayTest), with the broadphase walk's stack its own
// instead of the broadphase's one `m_rayTestStacks[0]`: the same walk and
// the same tests in the same order, which several threads may make at once
// while nothing changes the world (vehicles' sensors ticked side by side).
struct SwSingleRayCallback : public btBroadphaseRayCallback {
    btVector3 m_rayFromWorld;
    btVector3 m_rayToWorld;
    btTransform m_rayFromTrans;
    btTransform m_rayToTrans;
    const btCollisionWorld* m_world;
    btCollisionWorld::RayResultCallback& m_resultCallback;

    SwSingleRayCallback(const btVector3& rayFromWorld, const btVector3& rayToWorld, const btCollisionWorld* world, btCollisionWorld::RayResultCallback& resultCallback)
        : m_rayFromWorld(rayFromWorld), m_rayToWorld(rayToWorld), m_world(world), m_resultCallback(resultCallback) {
        m_rayFromTrans.setIdentity();
        m_rayFromTrans.setOrigin(m_rayFromWorld);
        m_rayToTrans.setIdentity();
        m_rayToTrans.setOrigin(m_rayToWorld);
        btVector3 rayDir = (rayToWorld - rayFromWorld);
        rayDir.normalize();
        m_rayDirectionInverse[0] = rayDir[0] == btScalar(0.0) ? btScalar(BT_LARGE_FLOAT) : btScalar(1.0) / rayDir[0];
        m_rayDirectionInverse[1] = rayDir[1] == btScalar(0.0) ? btScalar(BT_LARGE_FLOAT) : btScalar(1.0) / rayDir[1];
        m_rayDirectionInverse[2] = rayDir[2] == btScalar(0.0) ? btScalar(BT_LARGE_FLOAT) : btScalar(1.0) / rayDir[2];
        m_signs[0] = m_rayDirectionInverse[0] < 0.0;
        m_signs[1] = m_rayDirectionInverse[1] < 0.0;
        m_signs[2] = m_rayDirectionInverse[2] < 0.0;
        m_lambda_max = rayDir.dot(m_rayToWorld - m_rayFromWorld);
    }

    virtual bool process(const btBroadphaseProxy* proxy) {
        if (m_resultCallback.m_closestHitFraction == btScalar(0.f)) return false;
        btCollisionObject* collisionObject = (btCollisionObject*)proxy->m_clientObject;
        if (m_resultCallback.needsCollision(collisionObject->getBroadphaseHandle())) {
            m_world->rayTestSingle(m_rayFromTrans, m_rayToTrans, collisionObject, collisionObject->getCollisionShape(), collisionObject->getWorldTransform(), m_resultCallback);
        }
        return true;
    }
};

struct SwRayTester : btDbvt::ICollide {
    btBroadphaseRayCallback& m_rayCallback;
    SwRayTester(btBroadphaseRayCallback& orgCallback) : m_rayCallback(orgCallback) {}
    void Process(const btDbvtNode* leaf) {
        btDbvtProxy* proxy = (btDbvtProxy*)leaf->data;
        m_rayCallback.process(proxy);
    }
};

static void sw_ray_test(btCollisionWorld* world, btDbvtBroadphase* broadphase, const btVector3& from, const btVector3& to, btCollisionWorld::RayResultCallback& result) {
    SwSingleRayCallback rayCB(from, to, world, result);
    SwRayTester callback(rayCB);
    btAlignedObjectArray<const btDbvtNode*> stack;
    const btVector3 aabbMin(0, 0, 0), aabbMax(0, 0, 0);
    for (int i = 0; i < 2; i++) {
        broadphase->m_sets[i].rayTestInternal(broadphase->m_sets[i].m_root, from, to, rayCB.m_rayDirectionInverse, rayCB.m_signs, rayCB.m_lambda_max, aabbMin, aabbMax, stack, callback);
    }
}
// compound.cpp: the game's compound shape, and Bullet's compound-compound
// algorithm with its tree walk made cheaper (same results).
btCompoundShape* swb_new_compound_shape();
void swb_register_compound_pairs(btCollisionDispatcher* dispatcher);
// mesh.cpp: the ground meshes' shape, and Bullet's convex-concave and
// compound algorithms against them made cheaper (same results).
btBvhTriangleMeshShape* swb_new_mesh_shape(btStridingMeshInterface* mesh);
void swb_register_mesh_pairs(btCollisionDispatcher* dispatcher, btCollisionConfiguration* configuration, bool stock);

// parallel.cpp: the dispatcher.
btCollisionDispatcher* swb_new_dispatcher(btCollisionConfiguration* configuration);
void swb_dispatcher_set_threads(btCollisionDispatcher* dispatcher, int threads);
int swb_dispatcher_shared_pairs(btDispatcher* dispatcher);
long long swb_dispatcher_children(btDispatcher* dispatcher);
void swb_dispatcher_most_children(btDispatcher* dispatcher, int most);
long long swb_dispatcher_children_looked_for(btDispatcher* dispatcher);
void swb_dispatcher_new_step(btCollisionDispatcher* dispatcher);

// compound.cpp: whether our compounds keep their children's poses.
extern bool swb_pose_memo;

namespace {
// Worlds made from now on collide bodies with meshes by the
// configuration's own algorithms (swb_set_stock_mesh), to compare.
bool stock_mesh = false;
}  // namespace

extern "C" {

void swb_profile_apply(void);

SwWorld* swb_world_new(int rate) {
    // Bullet's own profile off unless asked for (prof.cpp).
    swb_profile_apply();
    SwWorld* w = new SwWorld;
    // sub_1400F4150: pools of 4096 manifolds and algorithms, EPA on.
    btDefaultCollisionConstructionInfo info;
    info.m_defaultMaxPersistentManifoldPoolSize = 4096;
    info.m_defaultMaxCollisionAlgorithmPoolSize = 4096;
    info.m_useEpaPenetrationAlgorithm = 1;
    w->configuration = new btDefaultCollisionConfiguration(info);
    // Bullet's dispatcher, the pairs collided on several threads when asked
    // (parallel.cpp; the same results).
    w->dispatcher = swb_new_dispatcher(w->configuration);
    // The configuration's btCompoundCompoundCollisionAlgorithm, the same
    // computation with a cheaper walk of the two trees (compound.cpp).
    swb_register_compound_pairs(w->dispatcher);
    // Its convex-concave and compound algorithms against the ground's
    // meshes, the same computations with fewer repeats (mesh.cpp).
    swb_register_mesh_pairs(w->dispatcher, w->configuration, stock_mesh);
    w->dispatcher->setNearCallback(near_callback);
    w->broadphase = new btDbvtBroadphase();
    w->solver = new btSequentialImpulseConstraintSolver();
    w->world = new SwDynamicsWorld(w->dispatcher, w->broadphase, w->solver, w->configuration);
    w->world->owner = w;
    w->trees = new SwTrees(w->world);
    w->world->setGravity(btVector3(0, -10, 0));
    w->world->setForceUpdateAllAabbs(false);
    btContactSolverInfo& s = w->world->getSolverInfo();
    // The constructor's values, which the original keeps (bullet_solver.md
    // B.2), written out so that they are seen; and the one it changes.
    s.m_numIterations = 10;
    s.m_erp = 0.2;
    s.m_erp2 = 0.2;
    s.m_globalCfm = 0;
    s.m_frictionERP = 0.2;
    s.m_frictionCFM = 0;
    s.m_sor = 1;
    s.m_damping = 1;
    s.m_restitution = 0;
    s.m_splitImpulse = 1;
    s.m_splitImpulsePenetrationThreshold = -.04f;
    s.m_splitImpulseTurnErp = 0.1f;
    s.m_warmstartingFactor = 0.85;
    s.m_solverMode = SOLVER_USE_WARMSTARTING | SOLVER_SIMD;
    s.m_minimumSolverBatchSize = 128;
    s.m_leastSquaresResidualThreshold = 0;
    s.m_linearSlop = (double)0.05f;
    w->rate = (float)(rate > 0 ? rate : 180);
    w->oriented = 0;
    w->substeps = 0;
    w->fast_threshold = 0;
    w->fast_count = 0;
    w->fast_pairs = 0;
    gContactAddedCallback = contact_added;
    w->world->setInternalTickCallback(hard_contacts, w, false);
    return w;
}

void swb_world_free(SwWorld* w) {
    if (!w) return;
    delete w->trees;
    for (size_t i = 0; i < w->ropes.size(); i++) delete w->ropes[i];
    w->ropes.clear();
    btDiscreteDynamicsWorld* world = w->world;
    for (int i = world->getNumConstraints() - 1; i >= 0; i--) {
        btTypedConstraint* c = world->getConstraint(i);
        world->removeConstraint(c);
    }
    delete world;
    delete w->solver;
    delete w->broadphase;
    delete w->dispatcher;
    delete w->configuration;
    delete w;
}

// Meshes made from now on get the game's contact callback (see
// contact_added) or not.
void swb_world_set_oriented_ground(SwWorld* w, int on) { w->oriented = on; }

// For the tests: the pairs of two compounds met from now on by the
// configuration's own btCompoundCompoundCollisionAlgorithm, to compare
// compound.cpp's against.
void swb_world_stock_compound_pairs(SwWorld* w) {
    w->dispatcher->registerCollisionCreateFunc(COMPOUND_SHAPE_PROXYTYPE, COMPOUND_SHAPE_PROXYTYPE,
                                               w->configuration->getCollisionAlgorithmCreateFunc(COMPOUND_SHAPE_PROXYTYPE, COMPOUND_SHAPE_PROXYTYPE));
}

// For the tests: the pairs of a body and a mesh met from now on by the
// configuration's own algorithms, to compare mesh.cpp's against.
void swb_world_stock_mesh_pairs(SwWorld* w) { swb_register_mesh_pairs(w->dispatcher, w->configuration, true); }

// For the tests: the islands solved from now on by Bullet's own loop, to
// compare islands.cpp's against.
void swb_world_stock_solver(SwWorld* w) { w->world->stock_solver = true; }

// How many times the pieces of one pair were shared out (parallel.cpp).
int swb_world_shared_pairs(SwWorld* w) { return swb_dispatcher_shared_pairs(w->world->getDispatcher()); }

// How many pairs of two vehicles' pieces were collided in the last sub-step,
// and how many are at most (parallel.cpp, thin_crowd).
long long swb_world_children(SwWorld* w) { return swb_dispatcher_children(w->world->getDispatcher()); }
void swb_world_most_children(SwWorld* w, int most) { swb_dispatcher_most_children(w->world->getDispatcher(), most); }
long long swb_world_children_looked_for(SwWorld* w) { return swb_dispatcher_children_looked_for(w->world->getDispatcher()); }

// How many threads collide the world's pairs and solve its islands in a
// step (parallel.cpp, islands.cpp; 1, as made: one after the other, as
// Bullet). The same results either way.
void swb_world_set_collision_threads(SwWorld* w, int threads) { swb_dispatcher_set_threads(w->dispatcher, threads); }

// The same for every world made from now on (on), or mesh.cpp's again.
// (And the children's poses computed every time, as Bullet does.)
void swb_set_stock_mesh(int on) {
    stock_mesh = on != 0;
    swb_pose_memo = on == 0;
}

void swb_world_set_rate(SwWorld* w, int rate) { w->rate = (float)(rate > 0 ? rate : 180); }

// Not the original's (SwDynamicsWorld::fast_meet): pairs of moving bodies
// closing by more than `threshold` metres in a sub-step are swept against
// each other; 0 (as made) leaves the original's discrete contacts alone.
void swb_world_set_fast_contacts(SwWorld* w, double threshold) { w->fast_threshold = threshold > 0 ? threshold : 0; }

// How many times a body was held back by it since the world was made.
long long swb_world_fast_count(const SwWorld* w) { return w->fast_count; }

// For the tests: how many pairs of bodies were looked at for it.
long long swb_world_fast_pairs(const SwWorld* w) { return w->fast_pairs; }

// One tick as the original makes it (sub_1404ED200): 1/60 s in fixed
// sub-steps of 1/rate, both worked out in single precision first.
int swb_world_step(SwWorld* w) {
    const float dt = 1.0f / 60.0f;
    const float fixed = 1.0f / w->rate;
    w->hard.clear();
    w->sums.clear();
    w->substeps = 0;
    w->trees->prepare(w->world->moving(), w->ghosts);
    swb_dispatcher_new_step(w->dispatcher);
    return w->world->stepSimulation((double)dt, 1000, (double)fixed);
}

// The standing trees (trees.h).
void swb_trees_leans(SwWorld* w, const double* rows) { w->trees->set_leans(rows); }
void swb_trees_add(SwWorld* w, uint32_t cell, int x, int z, const double* trees, int count) { w->trees->add_cell(cell, x, z, trees, count); }
void swb_trees_free(SwWorld* w, uint32_t cell) { w->trees->remove_cell(cell); }
void swb_tree_remove(SwWorld* w, uint64_t tree) { w->trees->remove(tree); }
int swb_tree_place(const SwWorld* w, uint64_t tree, double* centre) { return w->trees->place(tree, centre) ? 1 : 0; }
int swb_trees_bodies(const SwWorld* w) { return w->trees->bodies(); }

// The trees the last step felled, written up to `capacity`, the count
// returned.
int swb_trees_felled(const SwWorld* w, uint64_t* out, int capacity) {
    const int n = (int)w->trees->felled.size();
    for (int i = 0; i < n && i < capacity; i++) out[i] = w->trees->felled[i];
    return n;
}

// The hard contacts of the last step, in the order its sub-steps found
// them: written up to `capacity`, the count returned.
int swb_hard_contacts(const SwWorld* w, SwHard* out, int capacity) {
    const int n = (int)w->hard.size();
    for (int i = 0; i < n && i < capacity; i++) out[i] = w->hard[i];
    return n;
}

SwShape* swb_compound_new() {
    SwShape* s = new SwShape;
    // btCompoundShape(true), as sub_14076AB60 is called (compound.cpp).
    s->compound = swb_new_compound_shape();
    return s;
}

static void add_child(SwShape* s, const double* pose, btCollisionShape* child, int tag) {
    child->setUserIndex(tag);
    s->children.push_back(child);
    s->compound->addChildShape(pose_of(pose), child);
}

void swb_compound_box(SwShape* s, const double* pose, const double* half, int tag) {
    add_child(s, pose, new btBoxShape(btVector3(half[0], half[1], half[2])), tag);
}

void swb_compound_sphere(SwShape* s, const double* pose, double radius, int tag) {
    add_child(s, pose, new btSphereShape(radius), tag);
}

// Along the child's Y axis.
void swb_compound_cylinder(SwShape* s, const double* pose, double radius, double half_height, int tag) {
    add_child(s, pose, new btCylinderShape(btVector3(radius, half_height, radius)), tag);
}

// A convex hull of these points with this collision margin. The
// original's sloped pieces keep btConvexInternalShape's stock 0.04
// (sub_14077DE60 writes +96; the call after the hull is made,
// sub_14038EE50 slot +176, is initializePolyhedralFeatures, not
// setMargin): their points are drawn in by 0.042 and the margin gives
// 0.04 back. A negative margin keeps Bullet's own.
void swb_compound_hull(SwShape* s, const double* pose, const double* points, int count, double margin, int tag) {
    btConvexHullShape* hull = new btConvexHullShape(points, count, 3 * sizeof(double));
    if (margin >= 0) hull->setMargin(margin);
    hull->initializePolyhedralFeatures(0);
    add_child(s, pose, hull, tag);
}

int swb_compound_count(const SwShape* s) { return s->compound->getNumChildShapes(); }

void swb_compound_free(SwShape* s) {
    if (!s) return;
    for (size_t i = 0; i < s->children.size(); i++) delete s->children[i];
    delete s->compound;
    delete s;
}

static SwBody* add_body(SwWorld* w, btCollisionShape* shape, double mass, const double* inertia, const btTransform& pose, int group, int mask,
                        double friction, uint64_t user, int flags) {
    btVector3 local(0, 0, 0);
    if (!number(mass)) mass = 1;
    if (mass > 0) {
        if (inertia && numbers(inertia, 3)) {
            local = btVector3(inertia[0], inertia[1], inertia[2]);
        } else {
            shape->calculateLocalInertia(mass, local);
        }
    }
    // sub_1400EC950: all construction defaults (damping 0, rolling and
    // spinning friction 0, restitution 0, no additional damping), then the
    // wrapper's own.
    btRigidBody::btRigidBodyConstructionInfo info(mass, 0, shape, local);
    info.m_friction = friction;
    info.m_restitution = 0;
    // The start transform stays the identity and the pose is written over it
    // (sub_1400EC950; sub_1400F1C00 for a later one): the inertia in the
    // world is the unturned body's until the first sub-step has moved it.
    btRigidBody* body = new btRigidBody(info);
    body->setWorldTransform(pose);
    body->setInterpolationWorldTransform(pose);
    body->setUserPointer((void*)(uintptr_t)user);
    body->setSleepingThresholds(0.4, 0.5);
    // setupRigidBody (sub_1407AF200): the implicit gyroscopic torque.
    body->setFlags(BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_BODY);
    if (flags) body->setCollisionFlags(body->getCollisionFlags() | flags);
    if (group == 0 && mask == 0) {
        // The game's addRigidBody (sub_14084D0F0, read_collisions.md 1.1):
        // its AllFilter is 127, so dynamic 1 / 127, static 2 / 125.
        if (body->isStaticOrKinematicObject()) {
            w->world->addRigidBody(body, 2, 125);
        } else {
            w->world->addRigidBody(body, 1, 127);
        }
    } else {
        w->world->addRigidBody(body, group, mask);
    }
    SwBody* b = new SwBody;
    b->body = body;
    b->shape = shape;
    b->mesh = 0;
    return b;
}

// A body of a compound (the compound is taken over). `inertia` may be
// null: Bullet's own, as the original computes it for every body
// (btCompoundShape::calculateLocalInertia: the box of the AABB). `group`
// and `mask` both 0: Bullet's defaults (dynamic 1 / -1, static 2 / -3).
SwBody* swb_body_compound(SwWorld* w, SwShape* s, double mass, const double* inertia, const double* pose, int group, int mask, double friction,
                          uint64_t user) {
    bool core = false;
    for (size_t i = 0; i < s->children.size(); i++) core = core || s->children[i]->getUserIndex() == TAG_CORE;
    SwBody* b = add_body(w, s->compound, mass, inertia, pose_of(pose), group, mask, friction, user, core ? CUSTOM_MATERIAL : 0);
    b->children.swap(s->children);
    delete s;
    return b;
}

// Static ground: plain triangles, three corners each (9 doubles a
// triangle), as a btBvhTriangleMeshShape with quantized AABBs; no internal
// edge information, so met from either side.
SwBody* swb_body_mesh(SwWorld* w, const double* corners, int triangles, int group, int mask, double friction, uint64_t user) {
    btTriangleMesh* mesh = new btTriangleMesh(true, false);
    for (int i = 0; i < triangles; i++) {
        const double* c = corners + 9 * i;
        mesh->addTriangle(btVector3(c[0], c[1], c[2]), btVector3(c[3], c[4], c[5]), btVector3(c[6], c[7], c[8]), false);
    }
    btBvhTriangleMeshShape* shape = swb_new_mesh_shape(mesh);
    btTransform identity;
    identity.setIdentity();
    SwBody* b = add_body(w, shape, 0, 0, identity, group, mask, friction, user, w->oriented ? CUSTOM_MATERIAL | btCollisionObject::CF_DISABLE_VISUALIZE_OBJECT : 0);
    b->mesh = mesh;
    return b;
}

// One sub-mesh of a tile's collision mesh as the original makes it
// (sub_1401C2420: one static object per sub-mesh; shape sub_1400EE7E0):
// a btTriangleMesh(16-bit indices, 3-component vertices) of the corners in
// the mesh's own frame, as read from the file, a btBvhTriangleMeshShape with
// quantized AABBs over it, and the body put at the instance's frame
// (set_transform). The BVH, and so the order the triangles are met in, is
// that of the sub-mesh alone and of its own coordinates.
SwBody* swb_body_mesh_at(SwWorld* w, const double* corners, int triangles, const double* frame, int group, int mask, double friction, uint64_t user) {
    btTriangleMesh* mesh = new btTriangleMesh(false, false);
    for (int i = 0; i < triangles; i++) {
        const double* c = corners + 9 * i;
        mesh->addTriangle(btVector3(c[0], c[1], c[2]), btVector3(c[3], c[4], c[5]), btVector3(c[6], c[7], c[8]), false);
    }
    btBvhTriangleMeshShape* shape = swb_new_mesh_shape(mesh);
    SwBody* b = add_body(w, shape, 0, 0, frame_of(frame), group, mask, friction, user, w->oriented ? CUSTOM_MATERIAL | btCollisionObject::CF_DISABLE_VISUALIZE_OBJECT : 0);
    b->mesh = mesh;
    return b;
}

// The shape of swb_body_mesh (wide: 32-bit indices) or swb_body_mesh_at
// (16-bit) made ahead, on any thread, in no world: the same btTriangleMesh
// of the same corners and the same btBvhTriangleMeshShape over it, so that
// swb_body_mesh_made, which puts it into a world as those two do, makes the
// same body. Building the BVH is most of a tile's ground on the tick.
SwMesh* swb_mesh_new(const double* corners, int triangles, int wide) {
    btTriangleMesh* mesh = new btTriangleMesh(wide != 0, false);
    for (int i = 0; i < triangles; i++) {
        const double* c = corners + 9 * i;
        mesh->addTriangle(btVector3(c[0], c[1], c[2]), btVector3(c[3], c[4], c[5]), btVector3(c[6], c[7], c[8]), false);
    }
    SwMesh* m = new SwMesh;
    m->mesh = mesh;
    m->shape = swb_new_mesh_shape(mesh);
    return m;
}

void swb_mesh_free(SwMesh* m) {
    if (!m) return;
    delete m->shape;
    delete m->mesh;
    delete m;
}

// A mesh made ahead into the world (taken over): at the frame (12 doubles,
// as swb_body_mesh_at's) or, null, at the identity (swb_body_mesh's).
SwBody* swb_body_mesh_made(SwWorld* w, SwMesh* m, const double* frame, int group, int mask, double friction, uint64_t user) {
    btTransform pose;
    if (frame) {
        pose = frame_of(frame);
    } else {
        pose.setIdentity();
    }
    SwBody* b = add_body(w, m->shape, 0, 0, pose, group, mask, friction, user, w->oriented ? CUSTOM_MATERIAL | btCollisionObject::CF_DISABLE_VISUALIZE_OBJECT : 0);
    b->mesh = m->mesh;
    delete m;
    return b;
}

SwBody* swb_body_plane(SwWorld* w, const double* normal, double constant, double friction, uint64_t user) {
    btStaticPlaneShape* shape = new btStaticPlaneShape(btVector3(normal[0], normal[1], normal[2]), constant);
    btTransform identity;
    identity.setIdentity();
    return add_body(w, shape, 0, 0, identity, 2, -1, friction, user, 0);
}

// Takes a body out and frees it; its constraints must be gone first.
// A drill rod (sub_140408130 / sub_1400F58A0 / sub_1400ECFF0, axis 3): a
// btCylinderShapeZ of these half extents (its margin, as Bullet's
// constructor caps it, 0.1 of the smallest), Bullet's own inertia of it.
SwBody* swb_body_cylinder_z(SwWorld* w, const double* half, double mass, const double* pose, int group, int mask, double friction, uint64_t user) {
    btCylinderShapeZ* shape = new btCylinderShapeZ(btVector3(half[0], half[1], half[2]));
    return add_body(w, shape, mass, 0, pose_of(pose), group, mask, friction, user, 0);
}

// A character's capsule (event_create_capsule, sub_1400F5C80 -> sub_1400F06D0,
// the body by sub_1400EC950): a btCapsuleShape about Y of this radius and
// cylinder height, Bullet's inertia of it; never put to sleep when
// `no_sleep` (sub_1400EC950's a5: setActivationState(4) before the body is
// added).
SwBody* swb_body_capsule(SwWorld* w, double radius, double height, double mass, const double* pose, int group, int mask, double friction,
                         uint64_t user, int no_sleep) {
    btCapsuleShape* shape = new btCapsuleShape(radius, height);
    SwBody* b = add_body(w, shape, mass, 0, pose_of(pose), group, mask, friction, user, 0);
    if (no_sleep) b->body->setActivationState(DISABLE_DEACTIVATION);
    return b;
}

// The same along Z (its `a10` 3): a creature's trunk.
SwBody* swb_body_capsule_z(SwWorld* w, double radius, double height, double mass, const double* pose, int group, int mask, double friction,
                           uint64_t user) {
    btCapsuleShapeZ* shape = new btCapsuleShapeZ(radius, height);
    return add_body(w, shape, mass, 0, pose_of(pose), group, mask, friction, user, 0);
}

// A sphere (event_create_sphere, sub_1400F5A50 -> sub_1400F0430): a
// btSphereShape, Bullet's inertia of it.
SwBody* swb_body_sphere(SwWorld* w, double radius, double mass, const double* pose, int group, int mask, double friction, uint64_t user,
                        int no_sleep) {
    btSphereShape* shape = new btSphereShape(radius);
    SwBody* b = add_body(w, shape, mass, 0, pose_of(pose), group, mask, friction, user, 0);
    if (no_sleep) b->body->setActivationState(DISABLE_DEACTIVATION);
    return b;
}

// A loose object's box (event_create_box, sub_1400F5670 -> sub_1400F0000,
// the body by sub_1400EC950): a btBoxShape of these half extents (its
// margin inside), Bullet's inertia of it.
SwBody* swb_body_box(SwWorld* w, const double* half, double mass, const double* pose, int group, int mask, double friction, uint64_t user) {
    btBoxShape* shape = new btBoxShape(btVector3(half[0], half[1], half[2]));
    return add_body(w, shape, mass, 0, pose_of(pose), group, mask, friction, user, 0);
}

// event_set_ccd (sub_1400F1BC0): the swept sphere's radius and the motion
// threshold.
void swb_body_set_ccd(SwBody* b, double threshold, double radius) {
    b->body->setCcdMotionThreshold(threshold);
    b->body->setCcdSweptSphereRadius(radius);
}

// event_set_collision_flags (sub_1400F7A10 -> sub_1400F22E0): the flags
// written as they are, the body left where it is in the world.
void swb_body_set_collision_flags(SwBody* b, int flags) { b->body->setCollisionFlags(flags); }

// event_set_angular_factor (sub_1400F8650 -> sub_1400F2920): the same
// factor on the three axes.
void swb_body_set_angular_factor(SwBody* b, double factor) { b->body->setAngularFactor(factor); }

// event_set_angular_factor_axes (sub_1401090F0 of v1.15.33).
void swb_body_set_angular_factor_axes(SwBody* b, const double* f) { b->body->setAngularFactor(btVector3(f[0], f[1], f[2])); }

// event_set_mass (sub_1400F8860, applied by sub_1400F2A30): the shape's
// own inertia for the mass (calculateLocalInertia), then setMassProps.
void swb_body_set_mass(SwBody* b, double mass) {
    if (!number(mass)) return;
    btVector3 inertia(0, 0, 0);
    b->body->getCollisionShape()->calculateLocalInertia(mass, inertia);
    b->body->setMassProps(mass, inertia);
}

// event_set_friction (sub_1400F7960).
void swb_body_set_friction(SwBody* b, double friction) { b->body->setFriction(friction); }

// event_set_transform for a body with mass (sub_1400F7460 -> sub_1400F1C00):
// the world transform alone; neither the interpolation transform nor the
// body's activation is touched.
void swb_body_set_world_transform(SwBody* b, const double* pose) {
    if (numbers(pose, 7)) b->body->setWorldTransform(pose_of(pose));
}

// A drill rod's new length (sub_140449630 -> sub_1404016B0): the
// cylinder's implicit half extents written as they are (the margin not
// taken off), its scaling set to one, then the mass (sub_1400F2A30: the
// inertia of the shape anew, setMassProps).
void swb_body_set_cylinder(SwWorld* w, SwBody* b, const double* half, double mass) {
    btCylinderShape* shape = static_cast<btCylinderShape*>(b->shape);
    shape->setImplicitShapeDimensions(btVector3(half[0], half[1], half[2]));
    shape->setLocalScaling(btVector3(1, 1, 1));
    btVector3 local(0, 0, 0);
    if (mass > 0) shape->calculateLocalInertia(mass, local);
    b->body->setMassProps(mass, local);
    b->body->updateInertiaTensor();
    clean_pairs(w, b->body);
}

// sub_1400F1B40: out of the world and in again with another group / mask.
void swb_body_set_groups(SwWorld* w, SwBody* b, int group, int mask) {
    w->world->removeRigidBody(b->body);
    w->world->addRigidBody(b->body, group, mask);
}

// The pairs of all these bodies, about to be freed, in one go: Bullet looks
// through every pair there is, twice, for each body it takes out, and a
// thousand bodies in one place have half a million.
void swb_world_forget_pairs(SwWorld* w, SwBody* const* bodies, int count) {
    struct Theirs : public btOverlapCallback {
        std::unordered_set<const btBroadphaseProxy*> gone;
        virtual bool processOverlap(btBroadphasePair& pair) { return gone.count(pair.m_pProxy0) || gone.count(pair.m_pProxy1); }
    } theirs;
    for (int i = 0; i < count; i++) {
        if (bodies[i]) theirs.gone.insert(bodies[i]->body->getBroadphaseHandle());
    }
    w->world->getBroadphase()->getOverlappingPairCache()->processAllOverlappingPairs(&theirs, w->world->getDispatcher());
}

void swb_body_free(SwWorld* w, SwBody* b) {
    if (!b) return;
    // A rope lets go of a body that goes.
    for (size_t i = 0; i < w->ropes.size(); i++) {
        std::vector<SwRopeAnchor>& a = w->ropes[i]->anchors;
        for (size_t k = a.size(); k-- > 0;) {
            if (a[k].owner == b) a.erase(a.begin() + k);
        }
    }
    w->ignored.forget(b->body);
    w->world->removeRigidBody(b->body);
    delete b->body;
    for (size_t i = 0; i < b->children.size(); i++) delete b->children[i];
    delete b->shape;
    delete b->mesh;
    delete b;
}

// pose (7), linear velocity (3), angular velocity (3).
void swb_body_state(const SwBody* b, double* out) {
    const btTransform& t = b->body->getWorldTransform();
    const btVector3& p = t.getOrigin();
    btQuaternion q = t.getRotation();
    const btVector3& v = b->body->getLinearVelocity();
    const btVector3& a = b->body->getAngularVelocity();
    out[0] = p.x(); out[1] = p.y(); out[2] = p.z();
    out[3] = q.x(); out[4] = q.y(); out[5] = q.z(); out[6] = q.w();
    out[7] = v.x(); out[8] = v.y(); out[9] = v.z();
    out[10] = a.x(); out[11] = a.y(); out[12] = a.z();
}

// Bullet's activation state: 1 active, 2 island sleeping, 3 wants
// deactivation, 4 disable deactivation, 5 disable simulation.
int swb_body_activation(const SwBody* b) { return b->body->getActivationState(); }

void swb_body_activate(SwBody* b) { b->body->activate(true); }

// Whose the body is, for what is shared out among those who play (thin_crowd,
// fast_meet): any number above 0.
void swb_body_owner(SwBody* b, int owner) { b->body->setUserIndex2(owner); }
int swb_body_owned_by(const SwBody* b) { return b->body->getUserIndex2(); }

void swb_body_set_gravity(SwBody* b, const double* g) {
    if (numbers(g, 3)) b->body->setGravity(btVector3(g[0], g[1], g[2]));
}

void swb_body_set_damping(SwBody* b, double linear, double angular) {
    if (number(linear) && number(angular)) b->body->setDamping(linear, angular);
}

// event_set_sleeping_thresholds (sub_1400F8090): the linear and angular
// speeds under which a body may come to rest.
void swb_body_set_sleeping_thresholds(SwBody* b, double linear, double angular) { b->body->setSleepingThresholds(linear, angular); }

// event_set_deactivation_time (0x1401030A0).
void swb_body_set_idle(SwBody* b, double seconds) { b->body->setDeactivationTime(seconds); }

void swb_body_set_velocity(SwBody* b, const double* v, const double* w) {
    if (!numbers(v, 3) || !numbers(w, 3)) return;
    b->body->setLinearVelocity(btVector3(v[0], v[1], v[2]));
    b->body->setAngularVelocity(btVector3(w[0], w[1], w[2]));
}

void swb_body_set_pose(SwBody* b, const double* pose) {
    if (!numbers(pose, 7)) return;
    btTransform t = pose_of(pose);
    b->body->setWorldTransform(t);
    b->body->setInterpolationWorldTransform(t);
}

// A static body put elsewhere as the original's set_transform event does
// it (sub_1400F1C00): the world transform, then, for a body of no mass,
// its box in the broadphase made again (updateSingleAabb, sub_140772D20).
void swb_body_place_static(SwWorld* w, SwBody* b, const double* pose) {
    if (!numbers(pose, 7)) return;
    b->body->setWorldTransform(pose_of(pose));
    w->world->updateSingleAabb(b->body);
}

// Added to what acts on the body until the end of the next step (Bullet
// clears its forces after the last sub-step of stepSimulation).
void swb_body_force(SwBody* b, const double* force, const double* torque) {
    if (!numbers(force, 3) || !numbers(torque, 3)) return;
    b->body->applyCentralForce(btVector3(force[0], force[1], force[2]));
    b->body->applyTorque(btVector3(torque[0], torque[1], torque[2]));
}

// A force at a point given from the centre of mass, in the world's
// directions (btRigidBody::applyForce).
void swb_body_force_at(SwBody* b, const double* force, const double* at) {
    if (!numbers(force, 3) || !numbers(at, 3)) return;
    b->body->applyForce(btVector3(force[0], force[1], force[2]), btVector3(at[0], at[1], at[2]));
}

void swb_body_impulse(SwBody* b, const double* impulse, const double* at) {
    if (!numbers(impulse, 3) || !numbers(at, 3)) return;
    b->body->applyImpulse(btVector3(impulse[0], impulse[1], impulse[2]), btVector3(at[0], at[1], at[2]));
}

// Mass and the diagonal of the inertia in the body's frame.
void swb_body_mass(const SwBody* b, double* out) {
    const double inv = b->body->getInvMass();
    const btVector3& i = b->body->getInvInertiaDiagLocal();
    out[0] = inv > 0 ? 1.0 / inv : 0.0;
    out[1] = i.x() > 0 ? 1.0 / i.x() : 0.0;
    out[2] = i.y() > 0 ? 1.0 / i.y() : 0.0;
    out[3] = i.z() > 0 ? 1.0 / i.z() : 0.0;
}

// The original's per-pair "ignore collision" (set_ignore_collision_check).
void swb_body_ignore(SwWorld* w, SwBody* a, SwBody* b, int ignore) {
    w->ignored.set(a->body, b->body, ignore != 0);
    w->ignored.set(b->body, a->body, ignore != 0);
    clean_pairs(w, a->body);
}

// The box in the world of a body's compound children, those with the tag
// `skip` left out. 0 when nothing is left.
int swb_body_aabb(const SwBody* b, int skip, double* out) {
    const btTransform& t = b->body->getWorldTransform();
    const btCollisionShape* shape = b->shape;
    btVector3 lo(BT_LARGE_FLOAT, BT_LARGE_FLOAT, BT_LARGE_FLOAT), hi(-BT_LARGE_FLOAT, -BT_LARGE_FLOAT, -BT_LARGE_FLOAT);
    int found = 0;
    if (shape->isCompound()) {
        const btCompoundShape* c = static_cast<const btCompoundShape*>(shape);
        for (int i = 0; i < c->getNumChildShapes(); i++) {
            const btCollisionShape* child = c->getChildShape(i);
            if (child->getUserIndex() == skip) continue;
            btVector3 l, h;
            child->getAabb(t * c->getChildTransform(i), l, h);
            lo.setMin(l);
            hi.setMax(h);
            found = 1;
        }
    } else {
        shape->getAabb(t, lo, hi);
        found = 1;
    }
    out[0] = lo.x(); out[1] = lo.y(); out[2] = lo.z();
    out[3] = hi.x(); out[4] = hi.y(); out[5] = hi.z();
    return found;
}

// Whether the box of swb_body_aabb goes below `below` (bit 0) and above
// `above` (bit 1); -1 for a body without a part that counts. Children are
// gone through only until both are known, and not at all for a side the
// wide box does not reach (1 cm spare for its rounding).
int swb_body_reaches(const SwBody* b, int skip, double below, double above) {
    const btTransform& t = b->body->getWorldTransform();
    const btCollisionShape* shape = b->shape;
    btVector3 l, h;
    shape->getAabb(t, l, h);
    if (!shape->isCompound()) return (l.y() < below ? 1 : 0) | (h.y() > above ? 2 : 0);
    int open = (l.y() < below + 0.01 ? 1 : 0) | (h.y() > above - 0.01 ? 2 : 0), out = 0, found = 0;
    const btCompoundShape* c = static_cast<const btCompoundShape*>(shape);
    for (int i = 0; i < c->getNumChildShapes(); i++) {
        const btCollisionShape* child = c->getChildShape(i);
        if (child->getUserIndex() == skip) continue;
        found = 1;
        if (!open) break;
        child->getAabb(t * c->getChildTransform(i), l, h);
        if (l.y() < below) out |= 1;
        if (h.y() > above) out |= 2;
        open &= ~out;
    }
    return found ? out : -1;
}

// The box about the box of a body's shape, turned with it (six numbers).
void swb_body_wide_aabb(const SwBody* b, double* out) {
    btVector3 lo, hi;
    b->shape->getAabb(b->body->getWorldTransform(), lo, hi);
    out[0] = lo.x(); out[1] = lo.y(); out[2] = lo.z();
    out[3] = hi.x(); out[4] = hi.y(); out[5] = hi.z();
}

// A compound child: its pose in the body (7), its kind (0 box, 1 convex
// hull, 2 sphere, 3 cylinder, 4 other) and tag. 0 when there is none.
int swb_body_child(const SwBody* b, int index, double* pose, int* kind, int* tag) {
    if (!b->shape->isCompound()) return 0;
    const btCompoundShape* c = static_cast<const btCompoundShape*>(b->shape);
    if (index < 0 || index >= c->getNumChildShapes()) return 0;
    const btTransform& t = c->getChildTransform(index);
    btQuaternion q = t.getRotation();
    pose[0] = t.getOrigin().x(); pose[1] = t.getOrigin().y(); pose[2] = t.getOrigin().z();
    pose[3] = q.x(); pose[4] = q.y(); pose[5] = q.z(); pose[6] = q.w();
    const btCollisionShape* child = c->getChildShape(index);
    switch (child->getShapeType()) {
        case BOX_SHAPE_PROXYTYPE: *kind = 0; break;
        case CONVEX_HULL_SHAPE_PROXYTYPE: *kind = 1; break;
        case SPHERE_SHAPE_PROXYTYPE: *kind = 2; break;
        case CYLINDER_SHAPE_PROXYTYPE: *kind = 3; break;
        default: *kind = 4;
    }
    *tag = child->getUserIndex();
    return 1;
}

static SwJoint* add_joint(SwWorld* w, btTypedConstraint* c, int kind, int nocollide) {
    clean_pairs(w, &c->getRigidBodyA());
    clean_pairs(w, &c->getRigidBodyB());
    w->world->addConstraint(c, nocollide != 0);
    SwJoint* j = new SwJoint;
    j->constraint = c;
    j->kind = kind;
    return j;
}

// sub_1400F18E0: btHingeConstraint(rbA, rbB, frameA, frameB,
// useReferenceFrameA = false), no limit, motor off; it turns about the
// frames' Z axis.
SwJoint* swb_hinge(SwWorld* w, SwBody* a, SwBody* b, const double* fa, const double* fb, int nocollide) {
    btHingeConstraint* h = new btHingeConstraint(*a->body, *b->body, frame_of(fa), frame_of(fb), false);
    return add_joint(w, h, 0, nocollide);
}

void swb_hinge_limit(SwJoint* j, double low, double high, double softness, double bias, double relaxation) {
    if (j->kind != 0) return;
    static_cast<btHingeConstraint*>(j->constraint)->setLimit(low, high, softness, bias, relaxation);
}

// sub_1400F32A0: on or off, the target speed, the bound of the motor row's
// impulse in each sub-step.
// For prints: a hinge's motor as Bullet holds it (enabled, target, bound)
// and its axis in the world (frame A's Z through body A).
void swb_hinge_motor_state(const SwJoint* j, double* out) {
    if (j->kind != 0) return;
    btHingeConstraint* h = static_cast<btHingeConstraint*>(j->constraint);
    out[0] = h->getEnableAngularMotor() ? 1 : 0;
    out[1] = h->getMotorTargetVelocity();
    out[2] = h->getMaxMotorImpulse();
    const btVector3 ax = h->getRigidBodyA().getWorldTransform().getBasis() * h->getAFrame().getBasis().getColumn(2);
    out[3] = ax.x(); out[4] = ax.y(); out[5] = ax.z();
    const btVector3 wa = h->getRigidBodyA().getAngularVelocity(), wb = h->getRigidBodyB().getAngularVelocity();
    out[6] = (wb - wa).dot(ax);
}

void swb_hinge_motor(SwJoint* j, int on, double target, double max_impulse) {
    if (j->kind != 0 || !number(target) || !number(max_impulse)) return;
    static_cast<btHingeConstraint*>(j->constraint)->enableAngularMotor(on != 0, target, max_impulse);
}

// A constraint's m_appliedImpulse (btTypedConstraint+56 in the original's
// build): what the solver's last row of it applied in the last sub-step
// (solveGroupCacheFriendlyFinish sets it row by row). The original reads it
// after every step into a ball socket's record +80 when feedback is on
// (sub_1400F44D0, 0x1400F459E).
void swb_joint_feedback(SwJoint* j, int on) {
    j->constraint->enableFeedback(on != 0);
}

double swb_joint_applied_impulse(SwJoint* j) {
    return j->constraint->getAppliedImpulse();
}

double swb_hinge_angle(SwJoint* j) {
    if (j->kind != 0) return 0;
    return static_cast<btHingeConstraint*>(j->constraint)->getHingeAngle();
}

void swb_hinge_frames(SwJoint* j, const double* fa, const double* fb) {
    if (j->kind != 0 || !numbers(fa, 12) || !numbers(fb, 12)) return;
    static_cast<btHingeConstraint*>(j->constraint)->setFrames(frame_of(fa), frame_of(fb));
}

// sub_1400F1870: btSliderConstraint(rbA, rbB, frameA, frameB,
// useLinearReferenceFrameA = true), Bullet's defaults; it slides along
// the frames' X axis.
SwJoint* swb_slider(SwWorld* w, SwBody* a, SwBody* b, const double* fa, const double* fb, int nocollide) {
    btSliderConstraint* s = new SwSlider(*a->body, *b->body, frame_of(fa), frame_of(fb), true);
    return add_joint(w, s, 1, nocollide);
}

void swb_slider_limits(SwJoint* j, double lin_low, double lin_high, double ang_low, double ang_high) {
    if (j->kind != 1) return;
    btSliderConstraint* s = static_cast<btSliderConstraint*>(j->constraint);
    s->setLowerLinLimit(lin_low);
    s->setUpperLinLimit(lin_high);
    s->setLowerAngLimit(ang_low);
    s->setUpperAngLimit(ang_high);
}

// sub_1400F2F90: on or off, the target speed, the force (Bullet bounds
// the row's impulse by force / fps in each sub-step).
void swb_slider_motor(SwJoint* j, int on, double target, double max_force) {
    if (j->kind != 1 || !number(target) || !number(max_force)) return;
    btSliderConstraint* s = static_cast<btSliderConstraint*>(j->constraint);
    s->setPoweredLinMotor(on != 0);
    s->setTargetLinMotorVelocity(target);
    s->setMaxLinMotorForce(max_force);
}

// sub_1400F2F90's angular twin sub_1400F2FE0: the powered angular motor
// on, its force and target speed.
void swb_slider_angular_motor(SwJoint* j, double target, double max_force) {
    if (j->kind != 1 || !number(target) || !number(max_force)) return;
    btSliderConstraint* s = static_cast<btSliderConstraint*>(j->constraint);
    s->setPoweredAngMotor(true);
    s->setTargetAngMotorVelocity(target);
    s->setMaxAngMotorForce(max_force);
}

// m_linPos, which the original reads back after every step (0 before the
// first, see SwSlider).
double swb_slider_position(SwJoint* j) {
    if (j->kind != 1) return 0;
    return static_cast<btSliderConstraint*>(j->constraint)->getLinearPos();
}

void swb_slider_frames(SwJoint* j, const double* fa, const double* fb) {
    if (j->kind != 1 || !numbers(fa, 12) || !numbers(fb, 12)) return;
    static_cast<btSliderConstraint*>(j->constraint)->setFrames(frame_of(fa), frame_of(fb));
}

// btFixedConstraint (in 2.87 a 6-dof spring constraint with every axis
// locked); the original always adds it with collisions off.
SwJoint* swb_fixed(SwWorld* w, SwBody* a, SwBody* b, const double* fa, const double* fb) {
    btFixedConstraint* f = new btFixedConstraint(*a->body, *b->body, frame_of(fa), frame_of(fb));
    return add_joint(w, f, 2, 1);
}

SwJoint* swb_point(SwWorld* w, SwBody* a, SwBody* b, const double* pa, const double* pb, int nocollide) {
    btPoint2PointConstraint* p = new btPoint2PointConstraint(*a->body, *b->body, btVector3(pa[0], pa[1], pa[2]), btVector3(pb[0], pb[1], pb[2]));
    return add_joint(w, p, 3, nocollide);
}

// A fixed constraint's frames given anew (sub_140109CB0 of 1.15.33 on
// entity+1512, a swimming character's crouched capsule):
// btGeneric6DofSpring2Constraint::setFrames.
void swb_fixed_frames(SwJoint* j, const double* fa, const double* fb) {
    if (j->kind != 2 || !numbers(fa, 12) || !numbers(fb, 12)) return;
    static_cast<btFixedConstraint*>(j->constraint)->setFrames(frame_of(fa), frame_of(fb));
}

// A ball socket's place on its first body (sub_140109DD0 of 1.15.33 on
// entity+1504): btPoint2PointConstraint::setPivotA.
void swb_point_pivot(SwJoint* j, const double* pa) {
    if (j->kind != 3 || !numbers(pa, 3)) return;
    static_cast<btPoint2PointConstraint*>(j->constraint)->setPivotA(btVector3(pa[0], pa[1], pa[2]));
}

// event_create_constraint_cone_twist (sub_1400F6E00, applied by
// sub_1406F0C70): btConeTwistConstraint(rbA, rbB, rbAFrame, rbBFrame)
// (sub_1407AFC70 with init sub_1407B3520: Bullet 2.87's own, limits 1e30,
// softness 1, bias 0.3, relaxation 1, damping 0.01, fix threshold 0.05),
// added with the two bodies not colliding (the record's +16 = 1).
SwJoint* swb_cone_twist(SwWorld* w, SwBody* a, SwBody* b, const double* fa, const double* fb) {
    btConeTwistConstraint* c = new btConeTwistConstraint(*a->body, *b->body, frame_of(fa), frame_of(fb));
    return add_joint(w, c, 4, 1);
}

// event_set_constraint_cone_twist_limits (sub_1400F9130, applied by
// sub_1400F3030): setLimit(swingSpan1, swingSpan2, twistSpan, softness,
// biasFactor, relaxationFactor = 1), each a float of the event.
void swb_cone_twist_limit(SwJoint* j, double swing1, double swing2, double twist, double softness, double bias, double relaxation) {
    if (j->kind != 4) return;
    static_cast<btConeTwistConstraint*>(j->constraint)->setLimit(swing1, swing2, twist, softness, bias, relaxation);
}

// event_set_constraint_cone_twist_damping (sub_1400F9210, applied by
// sub_1400F30A0): m_damping.
void swb_cone_twist_damping(SwJoint* j, double damping) {
    if (j->kind != 4) return;
    static_cast<btConeTwistConstraint*>(j->constraint)->setDamping(damping);
}

// Takes the constraint out and adds it again, the bodies' collisions with
// each other on or off.
void swb_joint_relink(SwWorld* w, SwJoint* j, int nocollide) {
    w->world->removeConstraint(j->constraint);
    clean_pairs(w, &j->constraint->getRigidBodyA());
    clean_pairs(w, &j->constraint->getRigidBodyB());
    w->world->addConstraint(j->constraint, nocollide != 0);
}

void swb_joint_free(SwWorld* w, SwJoint* j) {
    if (!j) return;
    w->world->removeConstraint(j->constraint);
    delete j->constraint;
    delete j;
}

}  // extern "C"

namespace {

// The closest hit that is not of a skipped body nor of a child with the
// skipped tag; every group and mask is met (rays of our own are not the
// original's filtered queries).
struct Ray : public btCollisionWorld::ClosestRayResultCallback {
    const SwBody* const* skip;
    int count;
    int tag;

    Ray(const btVector3& from, const btVector3& to, const SwBody* const* skip, int count, int tag)
        : btCollisionWorld::ClosestRayResultCallback(from, to), skip(skip), count(count), tag(tag) {
        m_collisionFilterGroup = -1;
        m_collisionFilterMask = -1;
    }

    virtual bool needsCollision(btBroadphaseProxy* proxy) const {
        const btCollisionObject* o = static_cast<const btCollisionObject*>(proxy->m_clientObject);
        // A ghost is nothing a ray meets.
        if (o->getInternalType() == btCollisionObject::CO_GHOST_OBJECT) return false;
        for (int i = 0; i < count; i++) {
            if (skip[i] && skip[i]->body == o) return false;
        }
        return true;
    }

    virtual btScalar addSingleResult(btCollisionWorld::LocalRayResult& r, bool normalInWorldSpace) {
        const btCollisionShape* shape = r.m_collisionObject->getCollisionShape();
        if (tag != 0 && shape->isCompound() && r.m_localShapeInfo) {
            const btCompoundShape* c = static_cast<const btCompoundShape*>(shape);
            const int i = r.m_localShapeInfo->m_triangleIndex;
            if (i >= 0 && i < c->getNumChildShapes() && c->getChildShape(i)->getUserIndex() == tag) return m_closestHitFraction;
        }
        return btCollisionWorld::ClosestRayResultCallback::addSingleResult(r, normalInWorldSpace);
    }
};

}  // namespace

extern "C" {

// What a ray from `from` to `to` meets first: 1 and fraction (0..1),
// normal (3), point (3) in `out`, the object's user value in `user`; 0 for
// nothing.
int swb_ray(SwWorld* w, const double* from, const double* to, const SwBody* const* skip, int count, int tag, double* out, uint64_t* user) {
    if (!numbers(from, 3) || !numbers(to, 3)) return 0;
    const btVector3 a(from[0], from[1], from[2]), b(to[0], to[1], to[2]);
    Ray ray(a, b, skip, count, tag);
    sw_ray_test(w->world, w->broadphase, a, b, ray);
    uint64_t tree = 0;
    w->trees->ray(a, b, ray, tree);
    if (!ray.hasHit()) return 0;
    out[0] = ray.m_closestHitFraction;
    btVector3 n = ray.m_hitNormalWorld;
    if (n.length2() > 0) n.normalize();
    out[1] = n.x(); out[2] = n.y(); out[3] = n.z();
    out[4] = ray.m_hitPointWorld.x(); out[5] = ray.m_hitPointWorld.y(); out[6] = ray.m_hitPointWorld.z();
    *user = ray.m_collisionObject == w->trees->stand_in() ? tree : (uint64_t)(uintptr_t)ray.m_collisionObject->getUserPointer();
    return 1;
}

// What the contacts of the last step's sub-steps gave each object: its
// user, the summed impulse and its moment about the world's origin.
void swb_set_sum_contacts(int on) { g_sum_contacts = on != 0; }

int swb_contact_sums(const SwWorld* w, uint64_t* users, double* sums, int capacity) {
    const int n = (int)w->sums.size();
    for (int i = 0; i < n && i < capacity; i++) {
        users[i] = w->sums[i].user;
        for (int e = 0; e < 3; e++) {
            sums[6 * i + e] = w->sums[i].force[e];
            sums[6 * i + 3 + e] = w->sums[i].moment[e];
        }
    }
    return n;
}

// Every contact point of the last step (the dispatcher's manifolds):
// written up to `capacity`, the count returned.
int swb_contacts(const SwWorld* w, SwContact* out, int capacity) {
    btDispatcher* d = w->world->getDispatcher();
    int n = 0;
    for (int i = 0; i < d->getNumManifolds(); i++) {
        const btPersistentManifold* m = d->getManifoldByIndexInternal(i);
        // What a ghost overlaps is no contact (swb_ghost_contacts has it).
        if (nobody(m) || !m->getBody0()->hasContactResponse() || !m->getBody1()->hasContactResponse()) continue;
        const uint64_t u0 = (uint64_t)(uintptr_t)m->getBody0()->getUserPointer();
        const uint64_t u1 = (uint64_t)(uintptr_t)m->getBody1()->getUserPointer();
        for (int k = 0; k < m->getNumContacts(); k++) {
            if (n < capacity) {
                const btManifoldPoint& p = m->getContactPoint(k);
                SwContact& c = out[n];
                c.user0 = u0;
                c.user1 = u1;
                c.child0 = p.m_index0;
                c.child1 = p.m_index1;
                for (int e = 0; e < 3; e++) {
                    c.a[e] = p.getPositionWorldOnA()[e];
                    c.b[e] = p.getPositionWorldOnB()[e];
                    c.local_a[e] = p.m_localPointA[e];
                    c.local_b[e] = p.m_localPointB[e];
                    c.normal[e] = p.m_normalWorldOnB[e];
                }
                c.distance = p.getDistance();
                c.impulse = p.getAppliedImpulse();
                for (int e = 0; e < 3; e++)
                    c.friction[e] = p.m_appliedImpulseLateral1 * p.m_lateralFrictionDir1[e] + p.m_appliedImpulseLateral2 * p.m_lateralFrictionDir2[e];
            }
            n++;
        }
    }
    return n;
}

}  // extern "C"

// ---------------------------------------------------------------------------
// Wheels (reference/notes/read_wheels.md).

struct SwGhost {
    btPairCachingGhostObject* ghost;
    btCollisionShape* shape;
};

struct SwGhostContact {
    uint64_t user;
    int32_t rigid;
    int32_t pad;
    double at[3], normal[3];
};

namespace {

// The wheel's ray of the original (sub_1400F4BF0 as sub_1402BD050 calls it):
// group 127 against mask 255, triangles met from their front only
// (m_flags 1), every hit kept and the nearest taken that is no ball of a
// ray-cast wheel (the broadphase group `ball`), no ghost and not `own`.
// The bodies of the wheel's own vehicle are met like any other.
struct WheelRay : public btCollisionWorld::ClosestRayResultCallback {
    int ball;
    const btCollisionObject* own;

    WheelRay(const btVector3& from, const btVector3& to, int ball, const btCollisionObject* own)
        : btCollisionWorld::ClosestRayResultCallback(from, to), ball(ball), own(own) {
        m_collisionFilterGroup = 127;
        m_collisionFilterMask = 255;
        m_flags = btTriangleRaycastCallback::kF_FilterBackfaces;
    }

    virtual bool needsCollision(btBroadphaseProxy* proxy) const {
        const btCollisionObject* o = static_cast<const btCollisionObject*>(proxy->m_clientObject);
        if (o == own || o->getInternalType() != btCollisionObject::CO_RIGID_BODY) return false;
        if (ball != 0 && proxy->m_collisionFilterGroup == ball) return false;
        return btCollisionWorld::ClosestRayResultCallback::needsCollision(proxy);
    }
};

}  // namespace

extern "C" {

// As swb_ray, for a wheel (see WheelRay); `own` may be null.
int swb_wheel_ray(SwWorld* w, const double* from, const double* to, int ball, const SwBody* own, double* out, uint64_t* user) {
    if (!numbers(from, 3) || !numbers(to, 3)) return 0;
    const btVector3 a(from[0], from[1], from[2]), b(to[0], to[1], to[2]);
    WheelRay ray(a, b, ball, own ? own->body : 0);
    sw_ray_test(w->world, w->broadphase, a, b, ray);
    uint64_t tree = 0;
    w->trees->ray(a, b, ray, tree);
    if (!ray.hasHit()) return 0;
    out[0] = ray.m_closestHitFraction;
    btVector3 n = ray.m_hitNormalWorld;
    if (n.length2() > 0) n.normalize();
    out[1] = n.x(); out[2] = n.y(); out[3] = n.z();
    out[4] = ray.m_hitPointWorld.x(); out[5] = ray.m_hitPointWorld.y(); out[6] = ray.m_hitPointWorld.z();
    *user = ray.m_collisionObject == w->trees->stand_in() ? tree : (uint64_t)(uintptr_t)ray.m_collisionObject->getUserPointer();
    return 1;
}

// event_set_transform (sub_1400F1C00) with only the place changed: the
// body's world transform and nothing else - its velocities, its
// interpolation transform and its sleep stay as they are.
void swb_body_move(SwBody* b, const double* position) {
    if (!numbers(position, 3)) return;
    btTransform t = b->body->getWorldTransform();
    t.setOrigin(btVector3(position[0], position[1], position[2]));
    b->body->setWorldTransform(t);
}

// event_create_ghost (sub_1400F1360): a btPairCachingGhostObject with a
// sphere, added with its group and mask (0x1400F1395, the world's vt+64),
// then the broadphase's ghost pair callback set (0x1400F13D8, a new
// btGhostPairCallback each time; it keeps no state), then
// CF_NO_CONTACT_RESPONSE (0x1400F13E1). In that order: btDbvtBroadphase
// makes the pairs of a new proxy at once (createProxy, m_deferedcollide
// false), so the very first ghost of a world misses the pairs it is made
// in - the ground a wheel is put on - until they part and meet again;
// later ghosts find the callback of the one before. Its user index is
// `number`: what a ray that meets it tells it by (swb_ray_all).
SwGhost* swb_ghost_sphere(SwWorld* w, double radius, const double* pose, int group, int mask, int number) {
    static btGhostPairCallback callback;
    SwGhost* g = new SwGhost;
    g->shape = new btSphereShape(radius);
    g->ghost = new btPairCachingGhostObject();
    g->ghost->setCollisionShape(g->shape);
    g->ghost->setWorldTransform(pose_of(pose));
    g->ghost->setUserPointer((void*)(uintptr_t)(~(uint64_t)0));
    g->ghost->setUserIndex(number);
    w->world->addCollisionObject(g->ghost, group, mask);
    w->world->getBroadphase()->getOverlappingPairCache()->setInternalGhostPairCallback(&callback);
    g->ghost->setCollisionFlags(g->ghost->getCollisionFlags() | btCollisionObject::CF_NO_CONTACT_RESPONSE);
    w->ghosts.push_back(g->ghost);
    return g;
}

// event_create_ghost (sub_1400F11E0 -> sub_1400F1360) of a character
// (sub_1403ED840): a btPairCachingGhostObject with a btCapsuleShape about Y
// (sub_14077D2C0), added with its group and mask, the broadphase's ghost
// pair callback, then CF_NO_CONTACT_RESPONSE; its user value is the
// character's (the game's `+192`, the entity's user data).
SwGhost* swb_ghost_capsule(SwWorld* w, double radius, double height, const double* pose, int group, int mask, uint64_t user) {
    static btGhostPairCallback callback;
    SwGhost* g = new SwGhost;
    g->shape = new btCapsuleShape(radius, height);
    g->ghost = new btPairCachingGhostObject();
    g->ghost->setCollisionShape(g->shape);
    g->ghost->setWorldTransform(pose_of(pose));
    g->ghost->setUserPointer((void*)(uintptr_t)user);
    w->world->addCollisionObject(g->ghost, group, mask);
    w->world->getBroadphase()->getOverlappingPairCache()->setInternalGhostPairCallback(&callback);
    g->ghost->setCollisionFlags(g->ghost->getCollisionFlags() | btCollisionObject::CF_NO_CONTACT_RESPONSE);
    w->ghosts.push_back(g->ghost);
    return g;
}

void swb_ghost_free(SwWorld* w, SwGhost* g) {
    if (!g) return;
    w->ignored.forget(g->ghost);
    w->world->removeCollisionObject(g->ghost);
    for (size_t i = 0; i < w->ghosts.size(); i++) {
        if (w->ghosts[i] == g->ghost) {
            w->ghosts[i] = w->ghosts.back();
            w->ghosts.pop_back();
            break;
        }
    }
    delete g->ghost;
    delete g->shape;
    delete g;
}

// event_set_transform_ghost (sub_1400F20B0): the world transform alone.
void swb_ghost_set_pose(SwGhost* g, const double* pose) {
    if (numbers(pose, 7)) g->ghost->setWorldTransform(pose_of(pose));
}

// event_set_object_ghost_ignore_collisions (sub_1400F2E70): on the ghost's
// side only.
void swb_ghost_ignore(SwWorld* w, SwGhost* g, SwBody* b, int ignore) { w->ignored.set(g->ghost, b->body, ignore != 0); }

// What the ghost overlaps, as the original reads it back after a step
// (sub_1400EF780): for every pair of the ghost's own cache the manifolds of
// the world's pair, every point of them whatever its distance - the point
// on the other object, the normal out of the other object toward the
// ghost, the other object's user value and whether it is a rigid body.
int swb_ghost_contacts(SwWorld* w, SwGhost* g, SwGhostContact* out, int capacity) {
    btBroadphasePairArray& pairs = g->ghost->getOverlappingPairCache()->getOverlappingPairArray();
    btManifoldArray manifolds;
    int n = 0;
    for (int i = 0; i < pairs.size(); i++) {
        manifolds.resize(0);
        btBroadphasePair* pair = w->world->getPairCache()->findPair(pairs[i].m_pProxy0, pairs[i].m_pProxy1);
        if (!pair) continue;
        if (pair->m_algorithm) pair->m_algorithm->getAllContactManifolds(manifolds);
        for (int j = 0; j < manifolds.size(); j++) {
            const btPersistentManifold* m = manifolds[j];
            for (int k = 0; k < m->getNumContacts(); k++) {
                const btManifoldPoint& p = m->getContactPoint(k);
                const btCollisionObject* other;
                btVector3 at, normal;
                if (m->getBody0() == g->ghost) {
                    at = p.m_positionWorldOnB;
                    normal = p.m_normalWorldOnB;
                    other = m->getBody1();
                } else if (m->getBody1() == g->ghost) {
                    at = p.m_positionWorldOnA;
                    normal = -p.m_normalWorldOnB;
                    other = m->getBody0();
                } else {
                    continue;
                }
                if (n < capacity) {
                    SwGhostContact& c = out[n];
                    c.user = (uint64_t)(uintptr_t)other->getUserPointer();
                    c.rigid = other->getInternalType() == btCollisionObject::CO_RIGID_BODY ? 1 : 0;
                    c.pad = 0;
                    for (int e = 0; e < 3; e++) {
                        c.at[e] = at[e];
                        c.normal[e] = normal[e];
                    }
                }
                n++;
            }
        }
    }
    return n;
}

}  // extern "C"

// ---------------------------------------------------------------------------
// Projectiles and explosions (reference/notes/damage_weapons.md 4.4, 3.2).

struct SwRayHit {
    uint64_t user;
    int32_t child;
    int32_t ghost;  // the number of a ghost sphere, -1 for anything else
    double fraction;
    double point[3];
    double normal[3];
};

namespace {

// btCollisionWorld::AllHitsRayResultCallback as sub_1400F4BF0 uses it:
// every hit of every object the group and mask let through, with the
// compound child it was of. Its m_flags is 1 (the callback's +0x28 =
// v41 = 1): kF_FilterBackfaces, so a triangle of a mesh met from behind
// is not a hit - a round passes a one-sided wall from its back (a
// building's inside, the ground from under it).
struct AllRay : public btCollisionWorld::RayResultCallback {
    btVector3 from, to;
    std::vector<SwRayHit> hits;
    // The tree asked about, while it is one without a body.
    uint64_t tree;

    AllRay(const btVector3& a, const btVector3& b, int group, int mask) : from(a), to(b), tree(0) {
        m_collisionFilterGroup = group;
        m_collisionFilterMask = mask;
        m_flags = btTriangleRaycastCallback::kF_FilterBackfaces;
    }

    virtual btScalar addSingleResult(btCollisionWorld::LocalRayResult& r, bool normalInWorldSpace) {
        m_collisionObject = r.m_collisionObject;
        SwRayHit h;
        h.user = tree ? tree : (uint64_t)(uintptr_t)r.m_collisionObject->getUserPointer();
        h.child = r.m_localShapeInfo ? r.m_localShapeInfo->m_triangleIndex : -1;
        h.ghost = r.m_collisionObject->getUserIndex();
        h.fraction = r.m_hitFraction;
        const btVector3 n = normalInWorldSpace ? r.m_hitNormalLocal : r.m_collisionObject->getWorldTransform().getBasis() * r.m_hitNormalLocal;
        btVector3 p;
        p.setInterpolate3(from, to, r.m_hitFraction);
        for (int e = 0; e < 3; e++) {
            h.point[e] = p[e];
            h.normal[e] = n[e];
        }
        hits.push_back(h);
        return m_closestHitFraction;
    }
};

// The game's own mm_raycast_result_callback (v1.15.33 0x140105980, what the
// distance sensors and the cameras cast): as AllRay, but it does not ask an
// object of group 0x1000 (0x1400F77E0), and one without contact response -
// a remote player's bodies - or a ghost is no hit (0x1400FC8F0).
struct SolidRay : public AllRay {
    SolidRay(const btVector3& a, const btVector3& b, int group, int mask) : AllRay(a, b, group, mask) {}

    virtual bool needsCollision(btBroadphaseProxy* proxy) const {
        return !(proxy->m_collisionFilterGroup & 0x1000) && AllRay::needsCollision(proxy);
    }

    virtual btScalar addSingleResult(btCollisionWorld::LocalRayResult& r, bool normalInWorldSpace) {
        const btCollisionObject* o = r.m_collisionObject;
        if ((o->getCollisionFlags() & btCollisionObject::CF_NO_CONTACT_RESPONSE) || o->getInternalType() == btCollisionObject::CO_GHOST_OBJECT) return m_closestHitFraction;
        return AllRay::addSingleResult(r, normalInWorldSpace);
    }
};

}  // namespace

extern "C" {

// 0x140105980: swb_ray_all by the game's own callback.
int swb_ray_solid(SwWorld* w, const double* from, const double* to, int group, int mask, SwRayHit* out, int capacity) {
    if (!numbers(from, 3) || !numbers(to, 3)) return 0;
    const btVector3 a(from[0], from[1], from[2]), b(to[0], to[1], to[2]);
    if ((b - a).length2() <= 0) return 0;
    SolidRay ray(a, b, group, mask);
    sw_ray_test(w->world, w->broadphase, a, b, ray);
    const int n = (int)ray.hits.size();
    for (int i = 0; i < n && i < capacity; i++) out[i] = ray.hits[i];
    return n;
}

// sub_1400F4BF0: every hit of the segment, written up to `capacity`, the
// count returned (unsorted: the caller sorts them by distance).
int swb_ray_all(SwWorld* w, const double* from, const double* to, int group, int mask, SwRayHit* out, int capacity) {
    if (!numbers(from, 3) || !numbers(to, 3)) return 0;
    const btVector3 a(from[0], from[1], from[2]), b(to[0], to[1], to[2]);
    if ((b - a).length2() <= 0) return 0;
    AllRay ray(a, b, group, mask);
    sw_ray_test(w->world, w->broadphase, a, b, ray);
    w->trees->ray(a, b, ray, ray.tree);
    const int n = (int)ray.hits.size();
    for (int i = 0; i < n && i < capacity; i++) out[i] = ray.hits[i];
    return n;
}

// sub_1400F5410: a btGhostObject with a sphere of `radius` at `centre`,
// added with the group and mask and taken out again; the user values of
// what its broadphase pairs met (its box against theirs), in their order,
// written up to `capacity`, the count returned.
int swb_sphere_overlaps(SwWorld* w, const double* centre, double radius, int group, int mask, uint64_t* out, int capacity) {
    if (!numbers(centre, 3) || !number(radius)) return 0;
    static btGhostPairCallback callback;
    w->world->getBroadphase()->getOverlappingPairCache()->setInternalGhostPairCallback(&callback);
    btSphereShape shape(radius);
    btGhostObject ghost;
    ghost.setCollisionShape(&shape);
    btTransform t;
    t.setIdentity();
    t.setOrigin(btVector3(centre[0], centre[1], centre[2]));
    ghost.setWorldTransform(t);
    w->world->addCollisionObject(&ghost, group, mask);
    const int n = ghost.getNumOverlappingObjects();
    for (int i = 0; i < n && i < capacity; i++) out[i] = (uint64_t)(uintptr_t)ghost.getOverlappingObject(i)->getUserPointer();
    w->world->removeCollisionObject(&ghost);
    return n;
}

// A rope of `res` + 2 nodes in a line from `from` to `to`, a link between
// each two (btSoftBodyHelpers::CreateRope, sub_1407C99F0, no node fixed),
// of `mass` in all (setTotalMass, sub_1407DE7B0: each node's inverse mass
// times 1 / (mass / total)), with the original's settings after it
// (sub_1400EEDE0: piterations `iterations`, kDP `damping`; it also sets
// kCHR, kKHR, kSHR to 1, the hardness of contacts a rope never has). The
// world's gravity is the rope's (btSoftBodyWorldInfo::m_gravity,
// m_maxDisplacement 1000). It is in the world from now on
// (addSoftBody, sub_1407CD190).
SwRope* swb_rope_new(SwWorld* w, const double* from, const double* to, int res, double mass, double damping, int iterations) {
    SwRope* r = new SwRope;
    const int count = res + 2;
    const btVector3 a(from[0], from[1], from[2]), b(to[0], to[1], to[2]);
    r->nodes.resize(count);
    for (int i = 0; i < count; ++i) {
        const btScalar t = i / (btScalar)(count - 1);
        SwRopeNode& n = r->nodes[i];
        n.x = lerp(a, b, t);
        n.q = n.x;
        n.v = btVector3(0, 0, 0);
        n.f = btVector3(0, 0, 0);
        // The constructor: mass 1, its inverse 1.
        n.im = 1;
    }
    for (int i = 1; i < count; ++i) {
        SwRopeLink l;
        l.n0 = i - 1;
        l.n1 = i;
        l.rl = (r->nodes[l.n0].x - r->nodes[l.n1].x).length();
        l.c0 = 0;
        l.c1 = 0;
        r->links.push_back(l);
    }
    btScalar total = 0;
    for (int i = 0; i < count; ++i) total += r->nodes[i].im > 0 ? 1 / r->nodes[i].im : 0;
    for (int i = 0; i < count; ++i) r->nodes[i].im = 1.0 / (mass / total) * r->nodes[i].im;
    // initDefaults (sub_1407D98E0) and the game's settings.
    r->kDP = damping;
    r->kAHR = 0.7;
    r->kLST = 1;
    r->timescale = 1;
    r->piterations = iterations;
    r->sdt = 0;
    r->isdt = 0;
    r->update = true;
    r->gravity = w->world->getGravity();
    r->max_displacement = 1000;
    w->ropes.push_back(r);
    return r;
}

// btSoftBody::appendAnchor(node, body, localPivot, false, 1.0)
// (sub_1407D6C80, from event_create_rope's apply sub_1400F0D10): the node
// is held to the point `local` of the body, in its frame.
void swb_rope_anchor(SwRope* r, int node, SwBody* b, const double* local) {
    if (!r || !b || node < 0 || node >= (int)r->nodes.size()) return;
    SwRopeAnchor a;
    a.node = node;
    a.owner = b;
    a.body = b->body;
    a.local = btVector3(local[0], local[1], local[2]);
    a.influence = 1;
    a.c0 = rope::diagonal(0);
    a.c1 = btVector3(0, 0, 0);
    a.c2 = 0;
    a.impulse = btVector3(0, 0, 0);
    r->anchors.push_back(a);
}

// The game's `anchor+208` of the rope's anchor `i` (in the order they were
// appended): the impulse of the last anchor pass. False when it has none.
int swb_rope_anchor_impulse(const SwRope* r, int i, double* out) {
    if (!r || i < 0 || i >= (int)r->anchors.size()) return 0;
    const btVector3& v = r->anchors[i].impulse;
    out[0] = v.x();
    out[1] = v.y();
    out[2] = v.z();
    return 1;
}

// The game's rest length (sub_1407DDF30, event apply sub_1400F2AB0):
// every link `length / links` long, its square beside it.
void swb_rope_rest_length(SwRope* r, double length) {
    if (!r || !number(length)) return;
    const int links = (int)r->links.size();
    for (int i = 0; i < links; ++i) {
        r->links[i].rl = length / (double)links;
        r->links[i].c1 = length / (double)links * (length / (double)links);
    }
}

// The game's event_set_softbody_damping (sub_1400F7E90, applied as
// `sb+872 = value`): the rope's kDP.
void swb_rope_damping(SwRope* r, double damping) {
    if (r) r->kDP = damping;
}

// btSoftBody::addForce(force, node) (sub_1407D69D0): only on a node of
// mass; used up by the next step.
void swb_rope_force(SwRope* r, int node, const double* f) {
    if (!r || node < 0 || node >= (int)r->nodes.size() || !numbers(f, 3)) return;
    SwRopeNode& n = r->nodes[node];
    if (n.im > 0) n.f += btVector3(f[0], f[1], f[2]);
}

// The game's event_set_object_rope_node_velocity (sub_1401095E0 of
// v1.15.33): how fast a node goes.
void swb_rope_velocity(SwRope* r, int node, const double* v) {
    if (!r || node < 0 || node >= (int)r->nodes.size() || !numbers(v, 3)) return;
    r->nodes[node].v = btVector3(v[0], v[1], v[2]);
}

// Where the nodes are and how fast they go, 6 doubles each, written up to
// `capacity` nodes; the count returned.
int swb_rope_motion(const SwRope* r, double* out, int capacity) {
    if (!r) return 0;
    const int n = (int)r->nodes.size();
    for (int i = 0; i < n && i < capacity; ++i) {
        for (int k = 0; k < 3; ++k) {
            out[6 * i + k] = r->nodes[i].x[k];
            out[6 * i + 3 + k] = r->nodes[i].v[k];
        }
    }
    return n;
}

// A node put where a state file has it, going as it did (sub_14019DBA0's
// `node_i_x`, `node_i_v`; its `node_i_q` is the place again by the next
// predictMotion).
void swb_rope_place(SwRope* r, int node, const double* motion) {
    if (!r || node < 0 || node >= (int)r->nodes.size()) return;
    SwRopeNode& n = r->nodes[node];
    n.x = btVector3(motion[0], motion[1], motion[2]);
    n.q = n.x;
    n.v = btVector3(motion[3], motion[4], motion[5]);
}

// The nodes' positions, 3 doubles each, written up to `capacity` nodes;
// the count returned.
// The soft bodies' gravity (btSoftBodyWorldInfo::m_gravity, which they
// all share): the game sets it every tick to the gravity of a rope's
// height, the last rope's winning (sub_1404F67E0's last loop writes
// worldInfo+80 of each rope in turn).
void swb_ropes_set_gravity(SwWorld* w, double gy) {
    for (size_t i = 0; i < w->ropes.size(); ++i) w->ropes[i]->gravity = btVector3(0, gy, 0);
}

// A rope's first node: where it is and how fast it goes (6 doubles).
int swb_rope_head(const SwRope* r, double* out) {
    if (!r || r->nodes.empty()) return 0;
    const SwRopeNode& n = r->nodes[0];
    out[0] = n.x.x(); out[1] = n.x.y(); out[2] = n.x.z();
    out[3] = n.v.x(); out[4] = n.v.y(); out[5] = n.v.z();
    return 1;
}

int swb_rope_nodes(const SwRope* r, double* out, int capacity) {
    if (!r) return 0;
    const int n = (int)r->nodes.size();
    for (int i = 0; i < n && i < capacity; ++i) {
        out[3 * i] = r->nodes[i].x.x();
        out[3 * i + 1] = r->nodes[i].x.y();
        out[3 * i + 2] = r->nodes[i].x.z();
    }
    return n;
}

void swb_rope_free(SwWorld* w, SwRope* r) {
    if (!r) return;
    for (size_t i = 0; i < w->ropes.size(); i++) {
        if (w->ropes[i] == r) {
            w->ropes.erase(w->ropes.begin() + i);
            break;
        }
    }
    delete r;
}

}  // extern "C"
