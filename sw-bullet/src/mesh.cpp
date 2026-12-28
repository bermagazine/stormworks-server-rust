// Bullet 2.87's collisions of a body against the ground's meshes (a tile's
// sub-meshes, btBvhTriangleMeshShape with quantized AABBs), with the same
// arithmetic in the same order, made cheaper where it repeats itself, as
// compound.cpp does for two compounds.
//
// Two of the configuration's algorithms are replaced, each by a copy that
// makes the same calls in the same order (the same algorithms and manifolds
// made and freed, the same triangles handed on, the same contact points):
//
// * btConvexConcaveCollisionAlgorithm (a convex shape - a compound's child
//   or a body of its own - against a mesh). Bullet walks the mesh's BVH
//   from its root for every call (btQuantizedBvh::walkStacklessQuantized-
//   Tree): the leaves whose quantized box meets the quantized box of the
//   convex, in the tree's order. Here an algorithm keeps the leaves met by
//   a larger box around the last query, and while a query's quantized box
//   lies inside that one, it tests only those leaves, in the tree's order,
//   with the same integer test. A leaf the walk would reach meets the
//   query, so the larger box too, so it is in the list; a leaf of the list
//   that meets the query is one the walk reaches, as every node's box holds
//   its children's (checked once a mesh, else Bullet's own walk is used).
//   The same leaves come out in the same order; then each triangle is read
//   and handed on as Bullet's MyNodeOverlapCallback does.
//
// * btCompoundCollisionAlgorithm (a compound against a mesh). Most of its
//   time went into the walk of the compound's tree of children with the
//   mesh's box (collideTVNoStackAlloc: a ship's hundreds of nodes, each a
//   miss of the cache), every call, for every sub-mesh near. Here the
//   leaves met by a larger box are kept, in the walk's order, with their
//   boxes, and while the mesh's box lies inside it only those are tested,
//   in that order, with the same test: the walk hands on exactly the
//   leaves whose box meets the mesh's (a node's box holds its children's,
//   checked once a tree), and pruning keeps the others' order. Bullet's
//   also goes through every child twice a call (to refresh the manifolds
//   of those that have an algorithm, and to free those no longer near);
//   here those children are kept in a list in the children's order and
//   only they are gone through, in the same order. The mesh's box, the
//   same for every child, is computed once a call.

#include "btBulletCollisionCommon.h"
#include "BulletCollision/BroadphaseCollision/btDbvt.h"
#include "BulletCollision/BroadphaseCollision/btQuantizedBvh.h"
#include "BulletCollision/CollisionDispatch/btActivatingCollisionAlgorithm.h"
#include "BulletCollision/CollisionDispatch/btCollisionObjectWrapper.h"
#include "BulletCollision/CollisionDispatch/btCompoundCollisionAlgorithm.h"
#include "BulletCollision/CollisionDispatch/btConvexConcaveCollisionAlgorithm.h"
#include "BulletCollision/CollisionDispatch/btConvexConvexAlgorithm.h"
#include "BulletCollision/CollisionDispatch/btManifoldResult.h"
#include "BulletCollision/CollisionShapes/btOptimizedBvh.h"
#include "BulletCollision/CollisionShapes/btTriangleShape.h"
#include "BulletCollision/NarrowPhaseCollision/btSubSimplexConvexCast.h"
#include "BulletCollision/NarrowPhaseCollision/btVoronoiSimplexSolver.h"
#include "LinearMath/btAabbUtil2.h"
#include "LinearMath/btPoolAllocator.h"
#include "LinearMath/btQuickprof.h"

#include <algorithm>
#include <functional>
#include <vector>

#include "compound.h"

bool swb_pair_is_long();
void swb_share_pair(btDispatcher* dispatcher, int count, const std::function<void(int)>& work);

namespace {

// btQuantizedBvh's protected members, read through member pointers.
struct BvhPeek : btQuantizedBvh {
    static int btQuantizedBvh::*nodes() { return &BvhPeek::m_curNodeIndex; }
    static bool btQuantizedBvh::*quantized() { return &BvhPeek::m_useQuantization; }
    static btTraversalMode btQuantizedBvh::*mode() { return &BvhPeek::m_traversalMode; }
};

// The size of the dispatcher's pool's elements: algorithms larger than
// that are allocated by themselves (freeCollisionAlgorithm frees either).
int pool_element = 0;

void* allocate_algorithm(btDispatcher* dispatcher, int size) {
    if (size <= pool_element) return dispatcher->allocateCollisionAlgorithm(size);
    return btAlignedAlloc(static_cast<size_t>(size), 16);
}

}  // namespace

// The game's ground mesh: Bullet's, and beside it whether the leaf lists
// below may be used on it.
class SwMeshShape : public btBvhTriangleMeshShape {
public:
    explicit SwMeshShape(btStridingMeshInterface* mesh) : btBvhTriangleMeshShape(mesh, true, true) {}

    // The BVH, when it is one walked as walkStacklessQuantizedTree walks
    // it, with every node's box holding its children's; else 0.
    const btQuantizedBvh* walkable() const {
        const btQuantizedBvh* bvh = const_cast<SwMeshShape*>(this)->getOptimizedBvh();
        if (bvh != m_checked_bvh) {
            m_checked_bvh = bvh;
            m_walkable = bvh && check(bvh);
        }
        return m_walkable ? bvh : 0;
    }

private:
    static bool inside(const btQuantizedBvhNode& in, const btQuantizedBvhNode& out) {
        for (int i = 0; i < 3; i++) {
            if (in.m_quantizedAabbMin[i] < out.m_quantizedAabbMin[i] || in.m_quantizedAabbMax[i] > out.m_quantizedAabbMax[i]) return false;
        }
        return true;
    }

    static bool check(const btQuantizedBvh* bvh) {
        if (!(bvh->*BvhPeek::quantized()) || bvh->*BvhPeek::mode() != btQuantizedBvh::TRAVERSAL_STACKLESS) return false;
        const int count = bvh->*BvhPeek::nodes();
        const btAlignedObjectArray<btQuantizedBvhNode>& nodes = const_cast<btQuantizedBvh*>(bvh)->getQuantizedNodeArray();
        if (count < 1 || count > nodes.size()) return false;
        // The root's subtree is the whole array.
        if (!nodes[0].isLeafNode() ? nodes[0].getEscapeIndex() != count : count != 1) return false;
        for (int i = 0; i < count; i++) {
            const btQuantizedBvhNode& node = nodes[i];
            if (node.isLeafNode()) continue;
            const int end = i + node.getEscapeIndex();
            const int left = i + 1;
            if (left >= end) return false;
            const int right = left + (nodes[left].isLeafNode() ? 1 : nodes[left].getEscapeIndex());
            const int after = right + (right < end ? (nodes[right].isLeafNode() ? 1 : nodes[right].getEscapeIndex()) : 0);
            if (right >= end || after != end) return false;
            if (!inside(nodes[left], node) || !inside(nodes[right], node)) return false;
        }
        return true;
    }

    mutable const btQuantizedBvh* m_checked_bvh = 0;
    mutable bool m_walkable = false;
};

namespace {

// MyNodeOverlapCallback::processNode of btBvhTriangleMeshShape.cpp: the
// triangle of a leaf read from the mesh and handed on.
void process_node(const btStridingMeshInterface* m_meshInterface, btTriangleCallback* m_callback, int nodeSubPart, int nodeTriangleIndex) {
    const unsigned char* vertexbase;
    int numverts;
    PHY_ScalarType type;
    int stride;
    const unsigned char* indexbase;
    int indexstride;
    int numfaces;
    PHY_ScalarType indicestype;

    m_meshInterface->getLockedReadOnlyVertexIndexBase(&vertexbase, numverts, type, stride, &indexbase, indexstride, numfaces, indicestype, nodeSubPart);

    unsigned int* gfxbase = (unsigned int*)(indexbase + nodeTriangleIndex * indexstride);
    btAssert(indicestype == PHY_INTEGER || indicestype == PHY_SHORT || indicestype == PHY_UCHAR);

    btVector3 m_triangle[3];
    const btVector3& meshScaling = m_meshInterface->getScaling();
    for (int j = 2; j >= 0; j--) {
        int graphicsindex = indicestype == PHY_SHORT ? ((unsigned short*)gfxbase)[j] : indicestype == PHY_INTEGER ? gfxbase[j] : ((unsigned char*)gfxbase)[j];
        if (type == PHY_FLOAT) {
            float* graphicsbase = (float*)(vertexbase + graphicsindex * stride);
            m_triangle[j] = btVector3(graphicsbase[0] * meshScaling.getX(), graphicsbase[1] * meshScaling.getY(), graphicsbase[2] * meshScaling.getZ());
        } else {
            double* graphicsbase = (double*)(vertexbase + graphicsindex * stride);
            m_triangle[j] = btVector3(btScalar(graphicsbase[0]) * meshScaling.getX(), btScalar(graphicsbase[1]) * meshScaling.getY(), btScalar(graphicsbase[2]) * meshScaling.getZ());
        }
    }

    m_callback->processTriangle(m_triangle, nodeSubPart, nodeTriangleIndex);
    m_meshInterface->unLockReadOnlyVertexBase(nodeSubPart);
}

bool inside(const unsigned short* qmin, const unsigned short* qmax, const unsigned short* outmin, const unsigned short* outmax) {
    return qmin[0] >= outmin[0] && qmin[1] >= outmin[1] && qmin[2] >= outmin[2] && qmax[0] <= outmax[0] && qmax[1] <= outmax[1] && qmax[2] <= outmax[2];
}

// btQuantizedBvh::walkStacklessQuantizedTree from the root: `leaf` is
// called with the index of each leaf whose box meets the query's, in the
// walk's order.
template <class F>
void walk(const btQuantizedBvhNode* nodes, int end, const unsigned short* qmin, const unsigned short* qmax, F leaf) {
    const btQuantizedBvhNode* rootNode = nodes;
    int curIndex = 0;
    while (curIndex < end) {
        const unsigned aabbOverlap = testQuantizedAabbAgainstQuantizedAabb(qmin, qmax, rootNode->m_quantizedAabbMin, rootNode->m_quantizedAabbMax);
        const bool isLeafNode = rootNode->isLeafNode();
        if (isLeafNode && aabbOverlap) leaf(curIndex);
        if ((aabbOverlap != 0) || isLeafNode) {
            rootNode++;
            curIndex++;
        } else {
            const int escapeIndex = rootNode->getEscapeIndex();
            rootNode += escapeIndex;
            curIndex += escapeIndex;
        }
    }
}

// btConvexTriangleCallback, member for member and line for line, but that
// when the dispatcher gives the convex-convex algorithm for the convex and
// a triangle, that algorithm is kept for the callback's next triangles
// instead of being freed and made again for each: it keeps nothing from one
// call to the next (no manifold of its own: it is given this callback's,
// the same each time; its vertex arrays are emptied before they are used),
// so the same contacts come out. (Only the dispatcher's pool holds one
// element more meanwhile; where an algorithm is in memory changes nothing.)
ATTRIBUTE_ALIGNED16(class) SwTriangleCallback : public btTriangleCallback {
    btVector3 m_aabbMin;
    btVector3 m_aabbMax;

    const btCollisionObjectWrapper* m_convexBodyWrap;
    const btCollisionObjectWrapper* m_triBodyWrap;

    btManifoldResult* m_resultOut;
    btDispatcher* m_dispatcher;
    const btDispatcherInfo* m_dispatchInfoPtr;
    btScalar m_collisionMarginTriangle;

    // The algorithm kept, and whether the one the dispatcher gives may be.
    btCollisionAlgorithm* m_kept;
    bool m_tried;

public:
    BT_DECLARE_ALIGNED_ALLOCATOR();

    int m_triangleCount;

    btPersistentManifold* m_manifoldPtr;

    SwTriangleCallback(btDispatcher* dispatcher, const btCollisionObjectWrapper* body0Wrap, const btCollisionObjectWrapper* body1Wrap, bool isSwapped)
        : m_dispatcher(dispatcher), m_dispatchInfoPtr(0), m_kept(0), m_tried(false) {
        m_convexBodyWrap = isSwapped ? body1Wrap : body0Wrap;
        m_triBodyWrap = isSwapped ? body0Wrap : body1Wrap;

        //
        // create the manifold from the dispatcher 'manifold pool'
        //
        m_manifoldPtr = m_dispatcher->getNewManifold(m_convexBodyWrap->getCollisionObject(), m_triBodyWrap->getCollisionObject());

        clearCache();
    }

    virtual ~SwTriangleCallback() {
        if (m_kept) {
            m_kept->~btCollisionAlgorithm();
            m_dispatcher->freeCollisionAlgorithm(m_kept);
        }
        clearCache();
        m_dispatcher->releaseManifold(m_manifoldPtr);
    }

    void clearCache() { m_dispatcher->clearManifold(m_manifoldPtr); }

    void clearWrapperData() {
        m_convexBodyWrap = 0;
        m_triBodyWrap = 0;
    }

    const btVector3& getAabbMin() const { return m_aabbMin; }
    const btVector3& getAabbMax() const { return m_aabbMax; }

    void setTimeStepAndCounters(btScalar collisionMarginTriangle, const btDispatcherInfo& dispatchInfo, const btCollisionObjectWrapper* convexBodyWrap,
                                const btCollisionObjectWrapper* triBodyWrap, btManifoldResult* resultOut) {
        m_convexBodyWrap = convexBodyWrap;
        m_triBodyWrap = triBodyWrap;

        m_dispatchInfoPtr = &dispatchInfo;
        m_collisionMarginTriangle = collisionMarginTriangle;
        m_resultOut = resultOut;

        // recalc aabbs
        btTransform convexInTriangleSpace;
        convexInTriangleSpace = m_triBodyWrap->getWorldTransform().inverse() * m_convexBodyWrap->getWorldTransform();
        const btCollisionShape* convexShape = static_cast<const btCollisionShape*>(m_convexBodyWrap->getCollisionShape());
        // CollisionShape* triangleShape = static_cast<btCollisionShape*>(triBody->m_collisionShape);
        convexShape->getAabb(convexInTriangleSpace, m_aabbMin, m_aabbMax);
        btScalar extraMargin = collisionMarginTriangle + resultOut->m_closestPointDistanceThreshold;

        btVector3 extra(extraMargin, extraMargin, extraMargin);

        m_aabbMax += extra;
        m_aabbMin -= extra;
    }

    virtual void processTriangle(btVector3* triangle, int partId, int triangleIndex) {
        BT_PROFILE("btConvexTriangleCallback::processTriangle");

        if (!TestTriangleAgainstAabb2(triangle, m_aabbMin, m_aabbMax)) {
            return;
        }

        btCollisionAlgorithmConstructionInfo ci;
        ci.m_dispatcher1 = m_dispatcher;

        if (m_convexBodyWrap->getCollisionShape()->isConvex()) {
            btTriangleShape tm(triangle[0], triangle[1], triangle[2]);
            tm.setMargin(m_collisionMarginTriangle);

            btCollisionObjectWrapper triObWrap(m_triBodyWrap, &tm, m_triBodyWrap->getCollisionObject(), m_triBodyWrap->getWorldTransform(), partId,
                                               triangleIndex);  // correct transform?
            btCollisionAlgorithm* colAlgo = 0;
            bool kept = false;

            if (m_resultOut->m_closestPointDistanceThreshold > 0) {
                colAlgo = ci.m_dispatcher1->findAlgorithm(m_convexBodyWrap, &triObWrap, 0, BT_CLOSEST_POINT_ALGORITHMS);
            } else if (m_kept) {
                colAlgo = m_kept;
                kept = true;
            } else {
                colAlgo = ci.m_dispatcher1->findAlgorithm(m_convexBodyWrap, &triObWrap, m_manifoldPtr, BT_CONTACT_POINT_ALGORITHMS);
                // The convex and the triangles' shape types are the same for
                // every triangle, so is the dispatcher's choice.
                if (!m_tried) {
                    m_tried = true;
                    if (m_manifoldPtr && dynamic_cast<btConvexConvexAlgorithm*>(colAlgo)) {
                        m_kept = colAlgo;
                        kept = true;
                    }
                }
            }
            const btCollisionObjectWrapper* tmpWrap = 0;

            if (m_resultOut->getBody0Internal() == m_triBodyWrap->getCollisionObject()) {
                tmpWrap = m_resultOut->getBody0Wrap();
                m_resultOut->setBody0Wrap(&triObWrap);
                m_resultOut->setShapeIdentifiersA(partId, triangleIndex);
            } else {
                tmpWrap = m_resultOut->getBody1Wrap();
                m_resultOut->setBody1Wrap(&triObWrap);
                m_resultOut->setShapeIdentifiersB(partId, triangleIndex);
            }

            colAlgo->processCollision(m_convexBodyWrap, &triObWrap, *m_dispatchInfoPtr, m_resultOut);

            if (m_resultOut->getBody0Internal() == m_triBodyWrap->getCollisionObject()) {
                m_resultOut->setBody0Wrap(tmpWrap);
            } else {
                m_resultOut->setBody1Wrap(tmpWrap);
            }

            if (!kept) {
                colAlgo->~btCollisionAlgorithm();
                ci.m_dispatcher1->freeCollisionAlgorithm(colAlgo);
            }
        }
    }
};

// btConvexConcaveCollisionAlgorithm, member for member and line for line,
// but for the walk of the mesh and the triangle callback above.
ATTRIBUTE_ALIGNED16(class) SwConvexConcaveAlgorithm : public btActivatingCollisionAlgorithm {
    SwTriangleCallback m_btConvexTriangleCallback;
    bool m_isSwapped;

    // The mesh last met, and the leaves of its BVH (indices of its nodes)
    // that meet the box [m_qmin, m_qmax].
    const btCollisionShape* m_seen;
    const SwMeshShape* m_mesh;
    bool m_kept;
    unsigned short m_qmin[3], m_qmax[3];
    btAlignedObjectArray<int> m_leaves;

    // btBvhTriangleMeshShape::processAllTriangles.
    void all_triangles(const btConcaveShape* concaveShape, btTriangleCallback* callback, const btVector3& aabbMin, const btVector3& aabbMax) {
        if (concaveShape != m_seen) {
            m_seen = concaveShape;
            m_mesh = dynamic_cast<const SwMeshShape*>(concaveShape);
            m_kept = false;
        }
        const btQuantizedBvh* bvh = m_mesh ? m_mesh->walkable() : 0;
        if (!bvh) {
            m_kept = false;
            concaveShape->processAllTriangles(callback, aabbMin, aabbMax);
            return;
        }
        const btStridingMeshInterface* mesh = m_mesh->getMeshInterface();
        const btQuantizedBvhNode* nodes = &const_cast<btQuantizedBvh*>(bvh)->getQuantizedNodeArray()[0];
        const int end = bvh->*BvhPeek::nodes();
        // btQuantizedBvh::reportAabbOverlappingNodex.
        unsigned short int quantizedQueryAabbMin[3];
        unsigned short int quantizedQueryAabbMax[3];
        bvh->quantizeWithClamp(quantizedQueryAabbMin, aabbMin, 0);
        bvh->quantizeWithClamp(quantizedQueryAabbMax, aabbMax, 1);
        if (!m_kept || !inside(quantizedQueryAabbMin, quantizedQueryAabbMax, m_qmin, m_qmax)) {
            // A box larger by an eighth of the query's size and 0.1 on
            // every side; quantizing keeps the order, so it holds the
            // query's.
            const btVector3 grow = (aabbMax - aabbMin) * btScalar(0.125) + btVector3(0.1, 0.1, 0.1);
            unsigned short qmin[3], qmax[3];
            bvh->quantizeWithClamp(qmin, aabbMin - grow, 0);
            bvh->quantizeWithClamp(qmax, aabbMax + grow, 1);
            m_kept = false;
            if (!inside(quantizedQueryAabbMin, quantizedQueryAabbMax, qmin, qmax)) {
                // (Not a number somewhere.) Bullet's walk as it is.
                walk(nodes, end, quantizedQueryAabbMin, quantizedQueryAabbMax,
                     [&](int i) { process_node(mesh, callback, nodes[i].getPartId(), nodes[i].getTriangleIndex()); });
                return;
            }
            m_leaves.resize(0);
            walk(nodes, end, qmin, qmax, [&](int i) { m_leaves.push_back(i); });
            for (int k = 0; k < 3; k++) {
                m_qmin[k] = qmin[k];
                m_qmax[k] = qmax[k];
            }
            m_kept = true;
        }
        for (int k = 0; k < m_leaves.size(); k++) {
            const btQuantizedBvhNode& node = nodes[m_leaves[k]];
            if (testQuantizedAabbAgainstQuantizedAabb(quantizedQueryAabbMin, quantizedQueryAabbMax, node.m_quantizedAabbMin, node.m_quantizedAabbMax)) {
                process_node(mesh, callback, node.getPartId(), node.getTriangleIndex());
            }
        }
    }

public:
    BT_DECLARE_ALIGNED_ALLOCATOR();

    SwConvexConcaveAlgorithm(const btCollisionAlgorithmConstructionInfo& ci, const btCollisionObjectWrapper* body0Wrap, const btCollisionObjectWrapper* body1Wrap, bool isSwapped)
        : btActivatingCollisionAlgorithm(ci, body0Wrap, body1Wrap),
          m_btConvexTriangleCallback(ci.m_dispatcher1, body0Wrap, body1Wrap, isSwapped),
          m_isSwapped(isSwapped),
          m_seen(0),
          m_mesh(0),
          m_kept(false) {}

    virtual ~SwConvexConcaveAlgorithm() {}

    virtual void getAllContactManifolds(btManifoldArray& manifoldArray) {
        if (m_btConvexTriangleCallback.m_manifoldPtr) {
            manifoldArray.push_back(m_btConvexTriangleCallback.m_manifoldPtr);
        }
    }

    virtual void processCollision(const btCollisionObjectWrapper* body0Wrap, const btCollisionObjectWrapper* body1Wrap, const btDispatcherInfo& dispatchInfo,
                                  btManifoldResult* resultOut) {
        BT_PROFILE("btConvexConcaveCollisionAlgorithm::processCollision");

        const btCollisionObjectWrapper* convexBodyWrap = m_isSwapped ? body1Wrap : body0Wrap;
        const btCollisionObjectWrapper* triBodyWrap = m_isSwapped ? body0Wrap : body1Wrap;

        if (triBodyWrap->getCollisionShape()->isConcave()) {
            const btConcaveShape* concaveShape = static_cast<const btConcaveShape*>(triBodyWrap->getCollisionShape());

            if (convexBodyWrap->getCollisionShape()->isConvex()) {
                btScalar collisionMarginTriangle = concaveShape->getMargin();

                resultOut->setPersistentManifold(m_btConvexTriangleCallback.m_manifoldPtr);
                m_btConvexTriangleCallback.setTimeStepAndCounters(collisionMarginTriangle, dispatchInfo, convexBodyWrap, triBodyWrap, resultOut);

                m_btConvexTriangleCallback.m_manifoldPtr->setBodies(convexBodyWrap->getCollisionObject(), triBodyWrap->getCollisionObject());

                all_triangles(concaveShape, &m_btConvexTriangleCallback, m_btConvexTriangleCallback.getAabbMin(), m_btConvexTriangleCallback.getAabbMax());

                resultOut->refreshContactPoints();

                m_btConvexTriangleCallback.clearWrapperData();
            }
        }
    }

    // btConvexConcaveCollisionAlgorithm::calculateTimeOfImpact, as it is.
    virtual btScalar calculateTimeOfImpact(btCollisionObject* body0, btCollisionObject* body1, const btDispatcherInfo& dispatchInfo, btManifoldResult* resultOut) {
        (void)resultOut;
        (void)dispatchInfo;
        btCollisionObject* convexbody = m_isSwapped ? body1 : body0;
        btCollisionObject* triBody = m_isSwapped ? body0 : body1;

        btScalar squareMot0 = (convexbody->getInterpolationWorldTransform().getOrigin() - convexbody->getWorldTransform().getOrigin()).length2();
        if (squareMot0 < convexbody->getCcdSquareMotionThreshold()) {
            return btScalar(1.);
        }

        btTransform triInv = triBody->getWorldTransform().inverse();
        btTransform convexFromLocal = triInv * convexbody->getWorldTransform();
        btTransform convexToLocal = triInv * convexbody->getInterpolationWorldTransform();

        struct LocalTriangleSphereCastCallback : public btTriangleCallback {
            btTransform m_ccdSphereFromTrans;
            btTransform m_ccdSphereToTrans;
            btTransform m_meshTransform;

            btScalar m_ccdSphereRadius;
            btScalar m_hitFraction;

            LocalTriangleSphereCastCallback(const btTransform& from, const btTransform& to, btScalar ccdSphereRadius, btScalar hitFraction)
                : m_ccdSphereFromTrans(from), m_ccdSphereToTrans(to), m_ccdSphereRadius(ccdSphereRadius), m_hitFraction(hitFraction) {}

            virtual void processTriangle(btVector3* triangle, int partId, int triangleIndex) {
                BT_PROFILE("processTriangle");
                (void)partId;
                (void)triangleIndex;
                btTransform ident;
                ident.setIdentity();
                btConvexCast::CastResult castResult;
                castResult.m_fraction = m_hitFraction;
                btSphereShape pointShape(m_ccdSphereRadius);
                btTriangleShape triShape(triangle[0], triangle[1], triangle[2]);
                btVoronoiSimplexSolver simplexSolver;
                btSubsimplexConvexCast convexCaster(&pointShape, &triShape, &simplexSolver);
                if (convexCaster.calcTimeOfImpact(m_ccdSphereFromTrans, m_ccdSphereToTrans, ident, ident, castResult)) {
                    if (m_hitFraction > castResult.m_fraction) m_hitFraction = castResult.m_fraction;
                }
            }
        };

        if (triBody->getCollisionShape()->isConcave()) {
            btVector3 rayAabbMin = convexFromLocal.getOrigin();
            rayAabbMin.setMin(convexToLocal.getOrigin());
            btVector3 rayAabbMax = convexFromLocal.getOrigin();
            rayAabbMax.setMax(convexToLocal.getOrigin());
            btScalar ccdRadius0 = convexbody->getCcdSweptSphereRadius();
            rayAabbMin -= btVector3(ccdRadius0, ccdRadius0, ccdRadius0);
            rayAabbMax += btVector3(ccdRadius0, ccdRadius0, ccdRadius0);

            btScalar curHitFraction = btScalar(1.);
            LocalTriangleSphereCastCallback raycastCallback(convexFromLocal, convexToLocal, convexbody->getCcdSweptSphereRadius(), curHitFraction);

            raycastCallback.m_hitFraction = convexbody->getHitFraction();

            btCollisionObject* concavebody = triBody;

            btConcaveShape* triangleMesh = (btConcaveShape*)concavebody->getCollisionShape();

            if (triangleMesh) {
                triangleMesh->processAllTriangles(&raycastCallback, rayAabbMin, rayAabbMax);
            }

            if (raycastCallback.m_hitFraction < convexbody->getHitFraction()) {
                convexbody->setHitFraction(raycastCallback.m_hitFraction);
                return raycastCallback.m_hitFraction;
            }
        }

        return btScalar(1.);
    }

    struct CreateFunc : public btCollisionAlgorithmCreateFunc {
        virtual btCollisionAlgorithm* CreateCollisionAlgorithm(btCollisionAlgorithmConstructionInfo& ci, const btCollisionObjectWrapper* body0Wrap,
                                                               const btCollisionObjectWrapper* body1Wrap) {
            void* mem = allocate_algorithm(ci.m_dispatcher1, sizeof(SwConvexConcaveAlgorithm));
            return new (mem) SwConvexConcaveAlgorithm(ci, body0Wrap, body1Wrap, false);
        }
    };

    struct SwappedCreateFunc : public btCollisionAlgorithmCreateFunc {
        virtual btCollisionAlgorithm* CreateCollisionAlgorithm(btCollisionAlgorithmConstructionInfo& ci, const btCollisionObjectWrapper* body0Wrap,
                                                               const btCollisionObjectWrapper* body1Wrap) {
            void* mem = allocate_algorithm(ci.m_dispatcher1, sizeof(SwConvexConcaveAlgorithm));
            return new (mem) SwConvexConcaveAlgorithm(ci, body0Wrap, body1Wrap, true);
        }
    };
};

// btCompoundCollisionAlgorithm, member for member and line for line, but
// for the list of the children that have an algorithm (m_active, in the
// children's order) and the other's box computed once a call.
ATTRIBUTE_ALIGNED16(class) SwCompoundMeshAlgorithm : public btActivatingCollisionAlgorithm {
    btNodeStack stack2;
    btManifoldArray manifoldArray;

    btAlignedObjectArray<btCollisionAlgorithm*> m_childCollisionAlgorithms;
    bool m_isSwapped;

    class btPersistentManifold* m_sharedManifold;
    bool m_ownsManifold;

    int m_compoundShapeRevision;

    // The children whose entry above is not 0, in increasing order (but
    // for those appended by the walk, until it is done).
    btAlignedObjectArray<int> m_active;

    // The leaves of the compound's tree (their boxes and children) that
    // meet the box m_near_box, in the order collideTVNoStackAlloc meets
    // them; and the tree they are of, every node's box holding its
    // children's.
    struct Leaf {
        btDbvtVolume volume;
        int index;
    };
    btAlignedObjectArray<Leaf> m_near;
    // The children of a long pair to go through, and those of each piece of
    // them that got an algorithm (side_by_side).
    btAlignedObjectArray<int> m_meet;
    std::vector<btAlignedObjectArray<int> > m_new;
    btDbvtVolume m_near_box;
    bool m_near_kept;
    const btDbvtNode* m_tree_root;
    int m_tree_revision;
    btDbvtVolume m_tree_box;
    bool m_tree_nested;

    // btCompoundLeafCallback, but handed the other's box.
    struct LeafCallback : btDbvt::ICollide {
        const btCollisionObjectWrapper* m_compoundColObjWrap;
        const btCollisionObjectWrapper* m_otherObjWrap;
        btDispatcher* m_dispatcher;
        const btDispatcherInfo& m_dispatchInfo;
        btManifoldResult* m_resultOut;
        btCollisionAlgorithm** m_childCollisionAlgorithms;
        btPersistentManifold* m_sharedManifold;
        btAlignedObjectArray<int>* m_active;
        btVector3 aabbMin1, aabbMax1;
        // The compound when it is ours (its children's poses kept).
        const SwCompoundShape* m_sw;

        LeafCallback(const btCollisionObjectWrapper* compoundObjWrap, const btCollisionObjectWrapper* otherObjWrap, btDispatcher* dispatcher,
                     const btDispatcherInfo& dispatchInfo, btManifoldResult* resultOut, btCollisionAlgorithm** childCollisionAlgorithms,
                     btPersistentManifold* sharedManifold, btAlignedObjectArray<int>* active)
            : m_compoundColObjWrap(compoundObjWrap),
              m_otherObjWrap(otherObjWrap),
              m_dispatcher(dispatcher),
              m_dispatchInfo(dispatchInfo),
              m_resultOut(resultOut),
              m_childCollisionAlgorithms(childCollisionAlgorithms),
              m_sharedManifold(sharedManifold),
              m_active(active),
              m_sw(dynamic_cast<const SwCompoundShape*>(compoundObjWrap->getCollisionShape())) {
            // What ProcessChildShape computes for each child, the same for
            // all.
            m_otherObjWrap->getCollisionShape()->getAabb(m_otherObjWrap->getWorldTransform(), aabbMin1, aabbMax1);
        }

        void ProcessChildShape(const btCollisionShape* childShape, int index) {
            btAssert(index >= 0);
            const btCompoundShape* compoundShape = static_cast<const btCompoundShape*>(m_compoundColObjWrap->getCollisionShape());
            btAssert(index < compoundShape->getNumChildShapes());

            btTransform newChildWorldTrans;
            btVector3 aabbMin0, aabbMax0;
            child_pose(m_sw, compoundShape, index, m_compoundColObjWrap->getWorldTransform(), newChildWorldTrans, aabbMin0, aabbMax0);

            btVector3 extendAabb(m_resultOut->m_closestPointDistanceThreshold, m_resultOut->m_closestPointDistanceThreshold,
                                 m_resultOut->m_closestPointDistanceThreshold);
            aabbMin0 -= extendAabb;
            aabbMax0 += extendAabb;

            if (gCompoundChildShapePairCallback) {
                if (!gCompoundChildShapePairCallback(m_otherObjWrap->getCollisionShape(), childShape)) return;
            }

            if (TestAabbAgainstAabb2(aabbMin0, aabbMax0, aabbMin1, aabbMax1)) {
                btCollisionObjectWrapper compoundWrap(this->m_compoundColObjWrap, childShape, m_compoundColObjWrap->getCollisionObject(), newChildWorldTrans,
                                                      -1, index);

                btCollisionAlgorithm* algo = 0;

                if (m_resultOut->m_closestPointDistanceThreshold > 0) {
                    algo = m_dispatcher->findAlgorithm(&compoundWrap, m_otherObjWrap, 0, BT_CLOSEST_POINT_ALGORITHMS);
                } else {
                    // the contactpoint is still projected back using the original inverted worldtrans
                    if (!m_childCollisionAlgorithms[index]) {
                        m_childCollisionAlgorithms[index] = m_dispatcher->findAlgorithm(&compoundWrap, m_otherObjWrap, m_sharedManifold, BT_CONTACT_POINT_ALGORITHMS);
                        if (m_childCollisionAlgorithms[index]) m_active->push_back(index);
                    }
                    algo = m_childCollisionAlgorithms[index];
                }

                const btCollisionObjectWrapper* tmpWrap = 0;

                /// detect swapping case
                if (m_resultOut->getBody0Internal() == m_compoundColObjWrap->getCollisionObject()) {
                    tmpWrap = m_resultOut->getBody0Wrap();
                    m_resultOut->setBody0Wrap(&compoundWrap);
                    m_resultOut->setShapeIdentifiersA(-1, index);
                } else {
                    tmpWrap = m_resultOut->getBody1Wrap();
                    m_resultOut->setBody1Wrap(&compoundWrap);
                    m_resultOut->setShapeIdentifiersB(-1, index);
                }

                algo->processCollision(&compoundWrap, m_otherObjWrap, m_dispatchInfo, m_resultOut);

                if (m_resultOut->getBody0Internal() == m_compoundColObjWrap->getCollisionObject()) {
                    m_resultOut->setBody0Wrap(tmpWrap);
                } else {
                    m_resultOut->setBody1Wrap(tmpWrap);
                }
            }
        }

        void Process(const btDbvtNode* leaf) {
            int index = leaf->dataAsInt;

            const btCompoundShape* compoundShape = static_cast<const btCompoundShape*>(m_compoundColObjWrap->getCollisionShape());
            const btCollisionShape* childShape = compoundShape->getChildShape(index);

            ProcessChildShape(childShape, index);
        }
    };

    bool nested(const btDbvtNode* root) {
        stack2.resize(0);
        stack2.push_back(root);
        do {
            const btDbvtNode* n = stack2[stack2.size() - 1];
            stack2.pop_back();
            if (n->isinternal()) {
                if (!n->volume.Contain(n->childs[0]->volume) || !n->volume.Contain(n->childs[1]->volume)) return false;
                stack2.push_back(n->childs[0]);
                stack2.push_back(n->childs[1]);
            }
        } while (stack2.size() > 0);
        return true;
    }

    // tree->collideTVNoStackAlloc(tree->m_root, bounds, stack2, callback):
    // the leaves whose box meets `bounds`, every node above them meeting it
    // too (each holds the leaf's box), in its order. While `bounds` lies
    // in the box of the leaves kept, those leaves are tested instead, in
    // the same order.
    void children_near(const btCompoundShape* compoundShape, const btDbvt* tree, const btDbvtVolume& bounds, LeafCallback& callback) {
        const btDbvtNode* root = tree->m_root;
        if (!root) return;
        if (root != m_tree_root || compoundShape->getUpdateRevision() != m_tree_revision || !(root->volume.Mins() == m_tree_box.Mins()) ||
            !(root->volume.Maxs() == m_tree_box.Maxs())) {
            m_tree_root = root;
            m_tree_revision = compoundShape->getUpdateRevision();
            m_tree_box = root->volume;
            m_tree_nested = nested(root);
            m_near_kept = false;
        }
        if (!m_tree_nested) {
            tree->collideTVNoStackAlloc(root, bounds, stack2, callback);
            return;
        }
        if (!m_near_kept || !m_near_box.Contain(bounds)) {
            // A box larger by a twentieth of the query's size and 0.5 on
            // every side.
            const btVector3 grow = (bounds.Maxs() - bounds.Mins()) * btScalar(0.05) + btVector3(0.5, 0.5, 0.5);
            const btDbvtVolume box = btDbvtVolume::FromMM(bounds.Mins() - grow, bounds.Maxs() + grow);
            m_near_kept = false;
            if (!box.Contain(bounds)) {
                // (Not a number somewhere.) Bullet's walk as it is.
                tree->collideTVNoStackAlloc(root, bounds, stack2, callback);
                return;
            }
            m_near.resize(0);
            stack2.resize(0);
            stack2.push_back(root);
            do {
                const btDbvtNode* n = stack2[stack2.size() - 1];
                stack2.pop_back();
                if (Intersect(n->volume, box)) {
                    if (n->isinternal()) {
                        stack2.push_back(n->childs[0]);
                        stack2.push_back(n->childs[1]);
                    } else {
                        m_near.expand();
                        m_near[m_near.size() - 1].volume = n->volume;
                        m_near[m_near.size() - 1].index = n->dataAsInt;
                    }
                }
            } while (stack2.size() > 0);
            m_near_box = box;
            m_near_kept = true;
        }
        if (swb_pair_is_long()) {
            m_meet.resize(0);
            for (int k = 0; k < m_near.size(); k++) {
                if (Intersect(m_near[k].volume, bounds)) m_meet.push_back(m_near[k].index);
            }
            if (m_meet.size() > PIECE) {
                side_by_side(compoundShape, callback);
                return;
            }
        }
        for (int k = 0; k < m_near.size(); k++) {
            if (Intersect(m_near[k].volume, bounds)) {
                const int index = m_near[k].index;
                callback.ProcessChildShape(compoundShape->getChildShape(index), index);
            }
        }
    }

    // How many children one thread takes at a time.
    enum { PIECE = 4 };

    // The children m_meet on several threads. Each child has its own
    // algorithm and manifold; what they share, the result handed from one
    // to the next (which each sets up for itself) and the list of the new
    // ones, each piece has its own of.
    void side_by_side(const btCompoundShape* compoundShape, LeafCallback& callback) {
        const int count = m_meet.size(), pieces = (count + PIECE - 1) / PIECE;
        if ((int)m_new.size() < pieces) m_new.resize(pieces);
        swb_share_pair(m_dispatcher, pieces, [&](int p) {
            btManifoldResult result(*callback.m_resultOut);
            btAlignedObjectArray<int>& made = m_new[p];
            made.resize(0);
            LeafCallback own(callback);
            own.m_resultOut = &result;
            own.m_active = &made;
            for (int k = p * PIECE; k < btMin(count, (p + 1) * PIECE); k++) own.ProcessChildShape(compoundShape->getChildShape(m_meet[k]), m_meet[k]);
        });
        for (int p = 0; p < pieces; p++) {
            for (int k = 0; k < m_new[p].size(); k++) m_active.push_back(m_new[p][k]);
        }
    }

    void removeChildAlgorithms() {
        int numChildren = m_childCollisionAlgorithms.size();
        int i;
        for (i = 0; i < numChildren; i++) {
            if (m_childCollisionAlgorithms[i]) {
                m_childCollisionAlgorithms[i]->~btCollisionAlgorithm();
                m_dispatcher->freeCollisionAlgorithm(m_childCollisionAlgorithms[i]);
            }
        }
        m_active.resize(0);
    }

    void preallocateChildAlgorithms(const btCollisionObjectWrapper* body0Wrap, const btCollisionObjectWrapper* body1Wrap) {
        const btCollisionObjectWrapper* colObjWrap = m_isSwapped ? body1Wrap : body0Wrap;
        const btCollisionObjectWrapper* otherObjWrap = m_isSwapped ? body0Wrap : body1Wrap;
        btAssert(colObjWrap->getCollisionShape()->isCompound());

        const btCompoundShape* compoundShape = static_cast<const btCompoundShape*>(colObjWrap->getCollisionShape());

        int numChildren = compoundShape->getNumChildShapes();
        int i;

        m_childCollisionAlgorithms.resize(numChildren);
        m_active.resize(0);
        for (i = 0; i < numChildren; i++) {
            if (compoundShape->getDynamicAabbTree()) {
                m_childCollisionAlgorithms[i] = 0;
            } else {
                const btCollisionShape* childShape = compoundShape->getChildShape(i);

                btCollisionObjectWrapper childWrap(colObjWrap, childShape, colObjWrap->getCollisionObject(), colObjWrap->getWorldTransform(), -1,
                                                   i);  // wrong child trans, but unused (hopefully)
                m_childCollisionAlgorithms[i] = m_dispatcher->findAlgorithm(&childWrap, otherObjWrap, m_sharedManifold, BT_CONTACT_POINT_ALGORITHMS);
                if (m_childCollisionAlgorithms[i]) m_active.push_back(i);
            }
        }
    }

public:
    BT_DECLARE_ALIGNED_ALLOCATOR();

    SwCompoundMeshAlgorithm(const btCollisionAlgorithmConstructionInfo& ci, const btCollisionObjectWrapper* body0Wrap, const btCollisionObjectWrapper* body1Wrap,
                            bool isSwapped)
        : btActivatingCollisionAlgorithm(ci, body0Wrap, body1Wrap),
          m_isSwapped(isSwapped),
          m_sharedManifold(ci.m_manifold),
          m_near_kept(false),
          m_tree_root(0),
          m_tree_revision(-1),
          m_tree_nested(false) {
        m_ownsManifold = false;

        const btCollisionObjectWrapper* colObjWrap = m_isSwapped ? body1Wrap : body0Wrap;
        btAssert(colObjWrap->getCollisionShape()->isCompound());

        const btCompoundShape* compoundShape = static_cast<const btCompoundShape*>(colObjWrap->getCollisionShape());
        m_compoundShapeRevision = compoundShape->getUpdateRevision();

        preallocateChildAlgorithms(body0Wrap, body1Wrap);
    }

    virtual ~SwCompoundMeshAlgorithm() { removeChildAlgorithms(); }

    virtual void getAllContactManifolds(btManifoldArray& manifoldArray) {
        for (int k = 0; k < m_active.size(); k++) m_childCollisionAlgorithms[m_active[k]]->getAllContactManifolds(manifoldArray);
    }

    virtual btScalar calculateTimeOfImpact(btCollisionObject*, btCollisionObject*, const btDispatcherInfo&, btManifoldResult*) {
        btAssert(0);
        return 0.f;
    }

    virtual void processCollision(const btCollisionObjectWrapper* body0Wrap, const btCollisionObjectWrapper* body1Wrap, const btDispatcherInfo& dispatchInfo,
                                  btManifoldResult* resultOut) {
        const btCollisionObjectWrapper* colObjWrap = m_isSwapped ? body1Wrap : body0Wrap;
        const btCollisionObjectWrapper* otherObjWrap = m_isSwapped ? body0Wrap : body1Wrap;

        btAssert(colObjWrap->getCollisionShape()->isCompound());
        const btCompoundShape* compoundShape = static_cast<const btCompoundShape*>(colObjWrap->getCollisionShape());

        /// btCompoundShape might have changed:
        //// make sure the internal child collision algorithm caches are still valid
        if (compoundShape->getUpdateRevision() != m_compoundShapeRevision) {
            /// clear and update all
            removeChildAlgorithms();

            preallocateChildAlgorithms(body0Wrap, body1Wrap);
            m_compoundShapeRevision = compoundShape->getUpdateRevision();
        }

        if (m_childCollisionAlgorithms.size() == 0) return;

        const btDbvt* tree = compoundShape->getDynamicAabbTree();
        // use a dynamic aabb tree to cull potential child-overlaps
        LeafCallback callback(colObjWrap, otherObjWrap, m_dispatcher, dispatchInfo, resultOut, &m_childCollisionAlgorithms[0], m_sharedManifold, &m_active);

        /// we need to refresh all contact manifolds
        {
            BT_PROFILE("compound-mesh refresh");
            manifoldArray.resize(0);
            for (int k = 0; k < m_active.size(); k++) {
                const int i = m_active[k];
                m_childCollisionAlgorithms[i]->getAllContactManifolds(manifoldArray);
                for (int m = 0; m < manifoldArray.size(); m++) {
                    if (manifoldArray[m]->getNumContacts()) {
                        resultOut->setPersistentManifold(manifoldArray[m]);
                        resultOut->refreshContactPoints();
                        resultOut->setPersistentManifold(0);  //??necessary?
                    }
                }
                manifoldArray.resize(0);
            }
        }

        const int before = m_active.size();
        if (tree) {
            btVector3 localAabbMin, localAabbMax;
            btTransform otherInCompoundSpace;
            otherInCompoundSpace = colObjWrap->getWorldTransform().inverse() * otherObjWrap->getWorldTransform();
            otherObjWrap->getCollisionShape()->getAabb(otherInCompoundSpace, localAabbMin, localAabbMax);
            btVector3 extraExtends(resultOut->m_closestPointDistanceThreshold, resultOut->m_closestPointDistanceThreshold,
                                   resultOut->m_closestPointDistanceThreshold);
            localAabbMin -= extraExtends;
            localAabbMax += extraExtends;

            const ATTRIBUTE_ALIGNED16(btDbvtVolume) bounds = btDbvtVolume::FromMM(localAabbMin, localAabbMax);
            // process all children, that overlap with  the given AABB bounds
            children_near(compoundShape, tree, bounds, callback);

        } else {
            // iterate over all children, perform an AABB check inside ProcessChildShape
            int numChildren = m_childCollisionAlgorithms.size();
            int i;
            for (i = 0; i < numChildren; i++) {
                callback.ProcessChildShape(compoundShape->getChildShape(i), i);
            }
        }
        if (m_active.size() != before) std::sort(&m_active[0], &m_active[0] + m_active.size());

        {
            BT_PROFILE("compound-mesh apart");
            // iterate over all children, perform an AABB check inside ProcessChildShape
            manifoldArray.resize(0);
            btTransform newChildWorldTrans;
            btVector3 aabbMin0, aabbMax0;
            const btVector3& aabbMin1 = callback.aabbMin1;
            const btVector3& aabbMax1 = callback.aabbMax1;

            int kept = 0;
            for (int k = 0; k < m_active.size(); k++) {
                const int i = m_active[k];
                // if not longer overlapping, remove the algorithm
                child_pose(callback.m_sw, compoundShape, i, colObjWrap->getWorldTransform(), newChildWorldTrans, aabbMin0, aabbMax0);

                if (!TestAabbAgainstAabb2(aabbMin0, aabbMax0, aabbMin1, aabbMax1)) {
                    m_childCollisionAlgorithms[i]->~btCollisionAlgorithm();
                    m_dispatcher->freeCollisionAlgorithm(m_childCollisionAlgorithms[i]);
                    m_childCollisionAlgorithms[i] = 0;
                } else {
                    m_active[kept++] = i;
                }
            }
            m_active.resize(kept);
        }
    }

    struct CreateFunc : public btCollisionAlgorithmCreateFunc {
        virtual btCollisionAlgorithm* CreateCollisionAlgorithm(btCollisionAlgorithmConstructionInfo& ci, const btCollisionObjectWrapper* body0Wrap,
                                                               const btCollisionObjectWrapper* body1Wrap) {
            void* mem = allocate_algorithm(ci.m_dispatcher1, sizeof(SwCompoundMeshAlgorithm));
            return new (mem) SwCompoundMeshAlgorithm(ci, body0Wrap, body1Wrap, false);
        }
    };

    struct SwappedCreateFunc : public btCollisionAlgorithmCreateFunc {
        virtual btCollisionAlgorithm* CreateCollisionAlgorithm(btCollisionAlgorithmConstructionInfo& ci, const btCollisionObjectWrapper* body0Wrap,
                                                               const btCollisionObjectWrapper* body1Wrap) {
            void* mem = allocate_algorithm(ci.m_dispatcher1, sizeof(SwCompoundMeshAlgorithm));
            return new (mem) SwCompoundMeshAlgorithm(ci, body0Wrap, body1Wrap, true);
        }
    };
};

SwConvexConcaveAlgorithm::CreateFunc convex_mesh;
SwConvexConcaveAlgorithm::SwappedCreateFunc mesh_convex;
SwCompoundMeshAlgorithm::CreateFunc compound_mesh;
SwCompoundMeshAlgorithm::SwappedCreateFunc mesh_compound;

}  // namespace

// What a shape keeps and would make on first use, made now (parallel.cpp,
// before the pairs are collided side by side). Every compound and every
// mesh of a world is one of ours (swb_new_compound_shape,
// swb_new_mesh_shape), and asking each of thousands of pairs costs time.
void swb_prepare_shape(const btCollisionShape* shape) {
    if (shape->getShapeType() == COMPOUND_SHAPE_PROXYTYPE) {
        static_cast<const SwCompoundShape*>(shape)->flat_tree();
    } else if (shape->getShapeType() == TRIANGLE_MESH_SHAPE_PROXYTYPE) {
        static_cast<const SwMeshShape*>(shape)->walkable();
    }
}

// A ground mesh's shape (shim.cpp's swb_body_mesh, swb_body_mesh_at).
btBvhTriangleMeshShape* swb_new_mesh_shape(btStridingMeshInterface* mesh) { return new SwMeshShape(mesh); }

// The pairs of a convex shape or a compound and a triangle mesh collided as
// above, where the configuration has Bullet's convex-concave and compound
// algorithms for them; with `stock`, the configuration's own again.
void swb_register_mesh_pairs(btCollisionDispatcher* dispatcher, btCollisionConfiguration* configuration, bool stock) {
    pool_element = configuration->getCollisionAlgorithmPool()->getElementSize();
    const int MESH = TRIANGLE_MESH_SHAPE_PROXYTYPE;
    btCollisionAlgorithmCreateFunc* convex_concave = configuration->getCollisionAlgorithmCreateFunc(BOX_SHAPE_PROXYTYPE, MESH);
    btCollisionAlgorithmCreateFunc* concave_convex = configuration->getCollisionAlgorithmCreateFunc(MESH, BOX_SHAPE_PROXYTYPE);
    for (int i = 0; i < CONCAVE_SHAPES_START_HERE; i++) {
        if (!btBroadphaseProxy::isConvex(i)) continue;
        btCollisionAlgorithmCreateFunc* there = configuration->getCollisionAlgorithmCreateFunc(i, MESH);
        if (there == convex_concave) dispatcher->registerCollisionCreateFunc(i, MESH, stock ? there : &convex_mesh);
        btCollisionAlgorithmCreateFunc* back = configuration->getCollisionAlgorithmCreateFunc(MESH, i);
        if (back == concave_convex) dispatcher->registerCollisionCreateFunc(MESH, i, stock ? back : &mesh_convex);
    }
    dispatcher->registerCollisionCreateFunc(COMPOUND_SHAPE_PROXYTYPE, MESH,
                                            stock ? configuration->getCollisionAlgorithmCreateFunc(COMPOUND_SHAPE_PROXYTYPE, MESH) : &compound_mesh);
    dispatcher->registerCollisionCreateFunc(MESH, COMPOUND_SHAPE_PROXYTYPE,
                                            stock ? configuration->getCollisionAlgorithmCreateFunc(MESH, COMPOUND_SHAPE_PROXYTYPE) : &mesh_compound);
}
