// Bullet 2.87's compound-compound collision (btCompoundCompoundCollision-
// Algorithm, which the original registers: its btDefaultCollisionConfigu-
// ration, sub_140773000, puts that create function at +88), with the same
// arithmetic in the same order, made cheaper where it repeats itself.
//
// Most of a step went into its walk of the two children's trees
// (MycollideTT): every pair of nodes it meets moves the second node's box
// into the first compound's frame (btTransformAabb) before it tests the two
// boxes, and in a walk of two large trees the same node of the second is
// moved again for every node of the first that it meets. Here the walk is
// the same - the same pairs of nodes, tested in the same order, the same
// leaves handed on in the same order - over a flat copy of each tree, and
// a node's moved box is computed once in a walk and kept for the rest of
// it (the same function of the same node and the same transform, so the
// same doubles). Everything else is Bullet's code as it is, copied.
//
// The flat copy of a compound's tree is made the first time it is needed,
// and made again when the compound's revision, its root or its root's box
// have changed. Our compounds are only built with addChildShape before
// their body is made (shim.cpp); nothing moves a child afterwards.

#include "btBulletCollisionCommon.h"
#include "BulletCollision/BroadphaseCollision/btDbvt.h"
#include "BulletCollision/CollisionDispatch/btCollisionObjectWrapper.h"
#include "BulletCollision/CollisionDispatch/btCompoundCollisionAlgorithm.h"
#include "BulletCollision/CollisionDispatch/btCompoundCompoundCollisionAlgorithm.h"
#include "BulletCollision/CollisionDispatch/btHashedSimplePairCache.h"
#include "BulletCollision/CollisionDispatch/btManifoldResult.h"
#include "LinearMath/btAabbUtil2.h"
#include "LinearMath/btQuickprof.h"

#include <utility>
#include <vector>

extern btShapePairCallback gCompoundCompoundChildShapePairCallback;

#include "compound.h"

using sw_compound::FlatNode;

bool swb_pose_memo = true;
thread_local bool swb_dispatch_parallel = false;

namespace {

// The second tree's nodes' moved boxes of a walk (MyIntersect's), each
// computed once a walk: per thread, so that walks run side by side. A
// node's box is the walk's when its stamp is the walk's number.
struct MovedBoxes {
    btAlignedObjectArray<btDbvtVolume> moved;
    btAlignedObjectArray<unsigned> stamp;
    unsigned walks = 0;

    unsigned begin_walk(int nodes) {
        if (stamp.size() < nodes) {
            const int from = stamp.size();
            moved.resize(nodes);
            stamp.resize(nodes);
            for (int i = from; i < nodes; i++) stamp[i] = 0;
        }
        if (++walks == 0) {
            for (int i = 0; i < stamp.size(); i++) stamp[i] = 0;
            walks = 1;
        }
        return walks;
    }

    // Node `i`'s box moved by `xform` and grown by `threshold`, as
    // btCompoundCompoundCollisionAlgorithm.cpp's MyIntersect makes it.
    const btDbvtVolume& get(const btAlignedObjectArray<FlatNode>& tree, int i, const btTransform& xform, btScalar threshold) {
        if (stamp[i] != walks) {
            const btDbvtVolume& b = tree[i].volume;
            btVector3 newmin, newmax;
            btTransformAabb(b.Mins(), b.Maxs(), 0.f, xform, newmin, newmax);
            newmin -= btVector3(threshold, threshold, threshold);
            newmax += btVector3(threshold, threshold, threshold);
            moved[i] = btDbvtAabbMm::FromMM(newmin, newmax);
            stamp[i] = walks;
        }
        return moved[i];
    }
};

thread_local MovedBoxes moved_boxes;

}  // namespace

namespace {

// btCompoundCompoundLeafCallback, as it is, but handed the children's
// indices (the leaves' dataAsInt).
struct LeafCallback {
    int m_numOverlapPairs;
    const btCollisionObjectWrapper* m_compound0ColObjWrap;
    const btCollisionObjectWrapper* m_compound1ColObjWrap;
    btDispatcher* m_dispatcher;
    const btDispatcherInfo& m_dispatchInfo;
    btManifoldResult* m_resultOut;
    btHashedSimplePairCache* m_childCollisionAlgorithmCache;
    btPersistentManifold* m_sharedManifold;
    // The two compounds when they are ours (their children's poses kept).
    const SwCompoundShape* m_sw0;
    const SwCompoundShape* m_sw1;

    LeafCallback(const btCollisionObjectWrapper* compound1ObjWrap, const btCollisionObjectWrapper* compound0ObjWrap, btDispatcher* dispatcher,
                 const btDispatcherInfo& dispatchInfo, btManifoldResult* resultOut, btHashedSimplePairCache* childAlgorithmsCache,
                 btPersistentManifold* sharedManifold)
        : m_numOverlapPairs(0),
          m_compound0ColObjWrap(compound1ObjWrap),
          m_compound1ColObjWrap(compound0ObjWrap),
          m_dispatcher(dispatcher),
          m_dispatchInfo(dispatchInfo),
          m_resultOut(resultOut),
          m_childCollisionAlgorithmCache(childAlgorithmsCache),
          m_sharedManifold(sharedManifold),
          m_sw0(dynamic_cast<const SwCompoundShape*>(m_compound0ColObjWrap->getCollisionShape())),
          m_sw1(dynamic_cast<const SwCompoundShape*>(m_compound1ColObjWrap->getCollisionShape())) {}

    bool full() const { return false; }

    void Process(int childIndex0, int childIndex1) {
        BT_PROFILE("btCompoundCompoundLeafCallback::Process");
        m_numOverlapPairs++;

        const btCompoundShape* compoundShape0 = static_cast<const btCompoundShape*>(m_compound0ColObjWrap->getCollisionShape());
        const btCompoundShape* compoundShape1 = static_cast<const btCompoundShape*>(m_compound1ColObjWrap->getCollisionShape());

        const btCollisionShape* childShape0 = compoundShape0->getChildShape(childIndex0);
        const btCollisionShape* childShape1 = compoundShape1->getChildShape(childIndex1);

        btTransform newChildWorldTrans0, newChildWorldTrans1;
        btVector3 aabbMin0, aabbMax0, aabbMin1, aabbMax1;
        child_pose(m_sw0, compoundShape0, childIndex0, m_compound0ColObjWrap->getWorldTransform(), newChildWorldTrans0, aabbMin0, aabbMax0);
        child_pose(m_sw1, compoundShape1, childIndex1, m_compound1ColObjWrap->getWorldTransform(), newChildWorldTrans1, aabbMin1, aabbMax1);

        btVector3 thresholdVec(m_resultOut->m_closestPointDistanceThreshold, m_resultOut->m_closestPointDistanceThreshold,
                               m_resultOut->m_closestPointDistanceThreshold);

        aabbMin0 -= thresholdVec;
        aabbMax0 += thresholdVec;

        if (gCompoundCompoundChildShapePairCallback) {
            if (!gCompoundCompoundChildShapePairCallback(childShape0, childShape1)) return;
        }

        if (TestAabbAgainstAabb2(aabbMin0, aabbMax0, aabbMin1, aabbMax1)) {
            btCollisionObjectWrapper compoundWrap0(this->m_compound0ColObjWrap, childShape0, m_compound0ColObjWrap->getCollisionObject(),
                                                   newChildWorldTrans0, -1, childIndex0);
            btCollisionObjectWrapper compoundWrap1(this->m_compound1ColObjWrap, childShape1, m_compound1ColObjWrap->getCollisionObject(),
                                                   newChildWorldTrans1, -1, childIndex1);

            btSimplePair* pair = m_childCollisionAlgorithmCache->findPair(childIndex0, childIndex1);

            btCollisionAlgorithm* colAlgo = 0;
            if (m_resultOut->m_closestPointDistanceThreshold > 0) {
                colAlgo = m_dispatcher->findAlgorithm(&compoundWrap0, &compoundWrap1, 0, BT_CLOSEST_POINT_ALGORITHMS);
            } else {
                if (pair) {
                    colAlgo = (btCollisionAlgorithm*)pair->m_userPointer;
                } else {
                    colAlgo = m_dispatcher->findAlgorithm(&compoundWrap0, &compoundWrap1, m_sharedManifold, BT_CONTACT_POINT_ALGORITHMS);
                    pair = m_childCollisionAlgorithmCache->addOverlappingPair(childIndex0, childIndex1);
                    btAssert(pair);
                    pair->m_userPointer = colAlgo;
                }
            }

            btAssert(colAlgo);

            const btCollisionObjectWrapper* tmpWrap0 = m_resultOut->getBody0Wrap();
            const btCollisionObjectWrapper* tmpWrap1 = m_resultOut->getBody1Wrap();

            m_resultOut->setBody0Wrap(&compoundWrap0);
            m_resultOut->setBody1Wrap(&compoundWrap1);

            m_resultOut->setShapeIdentifiersA(-1, childIndex0);
            m_resultOut->setShapeIdentifiersB(-1, childIndex1);

            colAlgo->processCollision(&compoundWrap0, &compoundWrap1, m_dispatchInfo, m_resultOut);

            m_resultOut->setBody0Wrap(tmpWrap0);
            m_resultOut->setBody1Wrap(tmpWrap1);
        }
    }
};

// MyIntersect and MycollideTT of btCompoundCompoundCollisionAlgorithm.cpp,
// for compounds that are not ours (there are none; kept so that any would
// still collide as Bullet has it).
inline bool MyIntersect(const btDbvtAabbMm& a, const btDbvtAabbMm& b, const btTransform& xform, btScalar distanceThreshold) {
    btVector3 newmin, newmax;
    btTransformAabb(b.Mins(), b.Maxs(), 0.f, xform, newmin, newmax);
    newmin -= btVector3(distanceThreshold, distanceThreshold, distanceThreshold);
    newmax += btVector3(distanceThreshold, distanceThreshold, distanceThreshold);
    btDbvtAabbMm newb = btDbvtAabbMm::FromMM(newmin, newmax);
    return Intersect(a, newb);
}

void MycollideTT(const btDbvtNode* root0, const btDbvtNode* root1, const btTransform& xform, LeafCallback* callback, btScalar distanceThreshold) {
    if (root0 && root1) {
        int depth = 1;
        int treshold = btDbvt::DOUBLE_STACKSIZE - 4;
        btAlignedObjectArray<btDbvt::sStkNN> stkStack;
        ATTRIBUTE_ALIGNED16(btDbvt::sStkNN localStack[btDbvt::DOUBLE_STACKSIZE]);
        stkStack.initializeFromBuffer(&localStack, btDbvt::DOUBLE_STACKSIZE, btDbvt::DOUBLE_STACKSIZE);
        stkStack[0] = btDbvt::sStkNN(root0, root1);
        do {
            btDbvt::sStkNN p = stkStack[--depth];
            if (MyIntersect(p.a->volume, p.b->volume, xform, distanceThreshold)) {
                if (depth > treshold) {
                    stkStack.resize(stkStack.size() * 2);
                    treshold = stkStack.size() - 4;
                }
                if (p.a->isinternal()) {
                    if (p.b->isinternal()) {
                        stkStack[depth++] = btDbvt::sStkNN(p.a->childs[0], p.b->childs[0]);
                        stkStack[depth++] = btDbvt::sStkNN(p.a->childs[1], p.b->childs[0]);
                        stkStack[depth++] = btDbvt::sStkNN(p.a->childs[0], p.b->childs[1]);
                        stkStack[depth++] = btDbvt::sStkNN(p.a->childs[1], p.b->childs[1]);
                    } else {
                        stkStack[depth++] = btDbvt::sStkNN(p.a->childs[0], p.b);
                        stkStack[depth++] = btDbvt::sStkNN(p.a->childs[1], p.b);
                    }
                } else {
                    if (p.b->isinternal()) {
                        stkStack[depth++] = btDbvt::sStkNN(p.a, p.b->childs[0]);
                        stkStack[depth++] = btDbvt::sStkNN(p.a, p.b->childs[1]);
                    } else {
                        callback->Process(p.a->dataAsInt, p.b->dataAsInt);
                    }
                }
            }
        } while (depth);
    }
}

// The same walk over the flat copies: the same pairs, in the same order
// (the stack takes them as MycollideTT pushes them), the second node's
// moved box computed once a walk.
struct Pair {
    int a, b;
};

template <class Callback>
void collide_flat(const SwCompoundShape* s0, const SwCompoundShape* s1, const btTransform& xform, Callback* callback, btScalar distanceThreshold) {
    const btAlignedObjectArray<FlatNode>& t0 = s0->flat_tree();
    const btAlignedObjectArray<FlatNode>& t1 = s1->flat_tree();
    if (t0.size() == 0 || t1.size() == 0) return;
    MovedBoxes& boxes = moved_boxes;
    boxes.begin_walk(t1.size());
    btAlignedObjectArray<Pair> stack;
    Pair local[btDbvt::DOUBLE_STACKSIZE];
    stack.initializeFromBuffer(local, btDbvt::DOUBLE_STACKSIZE, btDbvt::DOUBLE_STACKSIZE);
    int depth = 1;
    int treshold = btDbvt::DOUBLE_STACKSIZE - 4;
    stack[0].a = 0;
    stack[0].b = 0;
    do {
        const Pair p = stack[--depth];
        const FlatNode& a = t0[p.a];
        if (Intersect(a.volume, boxes.get(t1, p.b, xform, distanceThreshold))) {
            if (depth > treshold) {
                stack.resize(stack.size() * 2);
                treshold = stack.size() - 4;
            }
            const FlatNode& b = t1[p.b];
            if (a.child1 >= 0) {
                if (b.child1 >= 0) {
                    stack[depth].a = a.child0, stack[depth++].b = b.child0;
                    stack[depth].a = a.child1, stack[depth++].b = b.child0;
                    stack[depth].a = a.child0, stack[depth++].b = b.child1;
                    stack[depth].a = a.child1, stack[depth++].b = b.child1;
                } else {
                    stack[depth].a = a.child0, stack[depth++].b = p.b;
                    stack[depth].a = a.child1, stack[depth++].b = p.b;
                }
            } else {
                if (b.child1 >= 0) {
                    stack[depth].a = p.a, stack[depth++].b = b.child0;
                    stack[depth].a = p.a, stack[depth++].b = b.child1;
                } else {
                    callback->Process(a.data, b.data);
                    if (callback->full()) return;
                }
            }
        }
    } while (depth);
}

// btCompoundCompoundCollisionAlgorithm, member for member and line for
// line, but for the walk.
class SwCompoundCompoundAlgorithm : public btCompoundCollisionAlgorithm {
    btHashedSimplePairCache* m_childCollisionAlgorithmCache;
    btSimplePairArray m_removePairs;
    int m_compoundShapeRevision0;
    int m_compoundShapeRevision1;

    void removeChildAlgorithms() {
        btSimplePairArray& pairs = m_childCollisionAlgorithmCache->getOverlappingPairArray();
        int numChildren = pairs.size();
        for (int i = 0; i < numChildren; i++) {
            if (pairs[i].m_userPointer) {
                btCollisionAlgorithm* algo = (btCollisionAlgorithm*)pairs[i].m_userPointer;
                algo->~btCollisionAlgorithm();
                m_dispatcher->freeCollisionAlgorithm(algo);
            }
        }
        m_childCollisionAlgorithmCache->removeAllPairs();
    }

public:
    SwCompoundCompoundAlgorithm(const btCollisionAlgorithmConstructionInfo& ci, const btCollisionObjectWrapper* body0Wrap,
                                const btCollisionObjectWrapper* body1Wrap, bool isSwapped)
        : btCompoundCollisionAlgorithm(ci, body0Wrap, body1Wrap, isSwapped) {
        void* ptr = btAlignedAlloc(sizeof(btHashedSimplePairCache), 16);
        m_childCollisionAlgorithmCache = new (ptr) btHashedSimplePairCache();
        const btCompoundShape* compoundShape0 = static_cast<const btCompoundShape*>(body0Wrap->getCollisionShape());
        m_compoundShapeRevision0 = compoundShape0->getUpdateRevision();
        const btCompoundShape* compoundShape1 = static_cast<const btCompoundShape*>(body1Wrap->getCollisionShape());
        m_compoundShapeRevision1 = compoundShape1->getUpdateRevision();
    }

    virtual ~SwCompoundCompoundAlgorithm() {
        removeChildAlgorithms();
        m_childCollisionAlgorithmCache->~btHashedSimplePairCache();
        btAlignedFree(m_childCollisionAlgorithmCache);
    }

    // How many pairs of children are collided.
    int children() const { return m_childCollisionAlgorithmCache->getNumOverlappingPairs(); }

    // The first `most` of them.
    void children(int most, std::vector<std::pair<int, int> >& into) const {
        const btSimplePairArray& pairs = m_childCollisionAlgorithmCache->getOverlappingPairArray();
        for (int i = 0; i < pairs.size() && i < most; i++) into.push_back(std::make_pair(pairs[i].m_indexA, pairs[i].m_indexB));
    }

    virtual void getAllContactManifolds(btManifoldArray& manifoldArray) {
        btSimplePairArray& pairs = m_childCollisionAlgorithmCache->getOverlappingPairArray();
        for (int i = 0; i < pairs.size(); i++) {
            if (pairs[i].m_userPointer) ((btCollisionAlgorithm*)pairs[i].m_userPointer)->getAllContactManifolds(manifoldArray);
        }
    }

    virtual btScalar calculateTimeOfImpact(btCollisionObject*, btCollisionObject*, const btDispatcherInfo&, btManifoldResult*) {
        btAssert(0);
        return 0.f;
    }

    virtual void processCollision(const btCollisionObjectWrapper* body0Wrap, const btCollisionObjectWrapper* body1Wrap, const btDispatcherInfo& dispatchInfo,
                                  btManifoldResult* resultOut) {
        const btCollisionObjectWrapper* col0ObjWrap = body0Wrap;
        const btCollisionObjectWrapper* col1ObjWrap = body1Wrap;

        const btCompoundShape* compoundShape0 = static_cast<const btCompoundShape*>(col0ObjWrap->getCollisionShape());
        const btCompoundShape* compoundShape1 = static_cast<const btCompoundShape*>(col1ObjWrap->getCollisionShape());

        const btDbvt* tree0 = compoundShape0->getDynamicAabbTree();
        const btDbvt* tree1 = compoundShape1->getDynamicAabbTree();
        if (!tree0 || !tree1) {
            return btCompoundCollisionAlgorithm::processCollision(body0Wrap, body1Wrap, dispatchInfo, resultOut);
        }
        if ((compoundShape0->getUpdateRevision() != m_compoundShapeRevision0) || (compoundShape1->getUpdateRevision() != m_compoundShapeRevision1)) {
            removeChildAlgorithms();
            m_compoundShapeRevision0 = compoundShape0->getUpdateRevision();
            m_compoundShapeRevision1 = compoundShape1->getUpdateRevision();
        }

        {
            BT_PROFILE("compound-compound refresh");
            btManifoldArray manifoldArray;
            btPersistentManifold localManifolds[4];
            manifoldArray.initializeFromBuffer(&localManifolds, 0, 4);
            btSimplePairArray& pairs = m_childCollisionAlgorithmCache->getOverlappingPairArray();
            for (int i = 0; i < pairs.size(); i++) {
                if (pairs[i].m_userPointer) {
                    btCollisionAlgorithm* algo = (btCollisionAlgorithm*)pairs[i].m_userPointer;
                    algo->getAllContactManifolds(manifoldArray);
                    for (int m = 0; m < manifoldArray.size(); m++) {
                        if (manifoldArray[m]->getNumContacts()) {
                            resultOut->setPersistentManifold(manifoldArray[m]);
                            resultOut->refreshContactPoints();
                            resultOut->setPersistentManifold(0);
                        }
                    }
                    manifoldArray.resize(0);
                }
            }
        }

        LeafCallback callback(col0ObjWrap, col1ObjWrap, this->m_dispatcher, dispatchInfo, resultOut, this->m_childCollisionAlgorithmCache, m_sharedManifold);

        const btTransform xform = col0ObjWrap->getWorldTransform().inverse() * col1ObjWrap->getWorldTransform();
        {
            BT_PROFILE("compound-compound tree walk");
            const SwCompoundShape* s0 = dynamic_cast<const SwCompoundShape*>(compoundShape0);
            const SwCompoundShape* s1 = dynamic_cast<const SwCompoundShape*>(compoundShape1);
            if (s0 && s1) {
                collide_flat(s0, s1, xform, &callback, resultOut->m_closestPointDistanceThreshold);
            } else {
                MycollideTT(tree0->m_root, tree1->m_root, xform, &callback, resultOut->m_closestPointDistanceThreshold);
            }
        }

        {
            BT_PROFILE("compound-compound pairs apart");
            const SwCompoundShape* sw0 = callback.m_sw0;
            const SwCompoundShape* sw1 = callback.m_sw1;
            btAssert(m_removePairs.size() == 0);
            btSimplePairArray& pairs = m_childCollisionAlgorithmCache->getOverlappingPairArray();
            btManifoldArray manifoldArray;
            btVector3 aabbMin0, aabbMax0, aabbMin1, aabbMax1;
            for (int i = 0; i < pairs.size(); i++) {
                if (pairs[i].m_userPointer) {
                    btCollisionAlgorithm* algo = (btCollisionAlgorithm*)pairs[i].m_userPointer;
                    {
                        btTransform newChildWorldTrans0;
                        child_pose(sw0, compoundShape0, pairs[i].m_indexA, col0ObjWrap->getWorldTransform(), newChildWorldTrans0, aabbMin0, aabbMax0);
                    }
                    btVector3 thresholdVec(resultOut->m_closestPointDistanceThreshold, resultOut->m_closestPointDistanceThreshold,
                                           resultOut->m_closestPointDistanceThreshold);
                    aabbMin0 -= thresholdVec;
                    aabbMax0 += thresholdVec;
                    {
                        btTransform newChildWorldTrans1;
                        child_pose(sw1, compoundShape1, pairs[i].m_indexB, col1ObjWrap->getWorldTransform(), newChildWorldTrans1, aabbMin1, aabbMax1);
                    }

                    aabbMin1 -= thresholdVec;
                    aabbMax1 += thresholdVec;

                    if (!TestAabbAgainstAabb2(aabbMin0, aabbMax0, aabbMin1, aabbMax1)) {
                        algo->~btCollisionAlgorithm();
                        m_dispatcher->freeCollisionAlgorithm(algo);
                        m_removePairs.push_back(btSimplePair(pairs[i].m_indexA, pairs[i].m_indexB));
                    }
                }
            }
            for (int i = 0; i < m_removePairs.size(); i++) {
                m_childCollisionAlgorithmCache->removeOverlappingPair(m_removePairs[i].m_indexA, m_removePairs[i].m_indexB);
            }
            m_removePairs.clear();
        }
    }

    struct CreateFunc : public btCollisionAlgorithmCreateFunc {
        virtual btCollisionAlgorithm* CreateCollisionAlgorithm(btCollisionAlgorithmConstructionInfo& ci, const btCollisionObjectWrapper* body0Wrap,
                                                               const btCollisionObjectWrapper* body1Wrap) {
            void* mem = ci.m_dispatcher1->allocateCollisionAlgorithm(sizeof(SwCompoundCompoundAlgorithm));
            return new (mem) SwCompoundCompoundAlgorithm(ci, body0Wrap, body1Wrap, false);
        }
    };
};

SwCompoundCompoundAlgorithm::CreateFunc compound_compound;

struct Count {
    int leaves, most;
    std::vector<std::pair<int, int> >* into;
    bool full() const { return leaves >= most; }
    void Process(int a, int b) {
        leaves++;
        if (into) into->push_back(std::make_pair(a, b));
    }
};

}  // namespace

// How many pairs of children two compounds collide: those of the last time,
// or for a pair that has not been gone through the ones whose boxes meet now,
// of which `most` are looked for. `into`, if given, gets the first of them.
int swb_children_met(const btBroadphasePair& pair, int most, std::vector<std::pair<int, int> >* into) {
    if (pair.m_algorithm) {
        const SwCompoundCompoundAlgorithm* ours = dynamic_cast<const SwCompoundCompoundAlgorithm*>(pair.m_algorithm);
        if (ours && into) ours->children(most, *into);
        return ours ? ours->children() : 0;
    }
    const btCollisionObject* o0 = static_cast<const btCollisionObject*>(pair.m_pProxy0->m_clientObject);
    const btCollisionObject* o1 = static_cast<const btCollisionObject*>(pair.m_pProxy1->m_clientObject);
    const SwCompoundShape* s0 = dynamic_cast<const SwCompoundShape*>(o0->getCollisionShape());
    const SwCompoundShape* s1 = dynamic_cast<const SwCompoundShape*>(o1->getCollisionShape());
    if (!s0 || !s1) return 0;
    Count count = {0, most, into};
    collide_flat(s0, s1, o0->getWorldTransform().inverse() * o1->getWorldTransform(), &count, 0);
    return count.leaves;
}

// A compound for a body (shim.cpp's swb_compound_new).
btCompoundShape* swb_new_compound_shape() { return new SwCompoundShape(); }

// The pairs of two compounds collided by the walk above; everything else
// as the configuration has it.
void swb_register_compound_pairs(btCollisionDispatcher* dispatcher) {
    dispatcher->registerCollisionCreateFunc(COMPOUND_SHAPE_PROXYTYPE, COMPOUND_SHAPE_PROXYTYPE, &compound_compound);
}
