// The narrow phase of a step (dispatchAllCollisionPairs: every overlapping
// pair's collision algorithm) on several threads, with the same results as
// Bullet's one thread going through the pairs in order.
//
// What one pair's processCollision touches that is not its own:
//
// * the dispatcher's array of manifolds. An algorithm made for a pair, or
//   for a child of a compound, takes a new manifold (getNewManifold: pushed
//   at the end of the array) and gives it back when it is freed
//   (releaseManifold: the last one moved into its place). The solver goes
//   through that array in its order, so the order must be Bullet's. Here,
//   while the pairs run side by side, a manifold is made at once (the pair
//   uses it) but each pair writes down what it did to the array, and after
//   all are done these are done to the array pair by pair in the pairs'
//   order, each pair's in its own order: what Bullet's one thread does, so
//   the same array. A manifold given back is cleared at once (as Bullet
//   does first) and freed when its turn comes;
// * the pools of algorithms and manifolds: taken under a lock. Where an
//   algorithm or a manifold lies in memory changes nothing computed;
// * what sw-bullet keeps on the shapes (compound.h, mesh.cpp): the flat
//   copies of the compounds' trees and whether a mesh may be walked by its
//   kept leaves are made before, on this thread; the moved boxes of a walk
//   are per thread; the children's poses are computed each time meanwhile;
// * Bullet's counters of calls (gNumGjkChecks, gFindSimplePairs, ...),
//   which nothing reads.
//
// Everything else a pair's algorithm writes is its own: its manifold's
// points, its children's algorithms and caches, the pair's m_algorithm.
// The contact callback (shim.cpp's contact_added) changes only the point.
// Bullet's own profile is not made for threads: while it is on, the pairs
// go one after the other as before.

#include "btBulletCollisionCommon.h"
#include "BulletCollision/BroadphaseCollision/btOverlappingPairCache.h"
#include "BulletCollision/CollisionDispatch/btCollisionDispatcher.h"
#include "LinearMath/btPoolAllocator.h"

#include <atomic>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

extern int gNumManifold;
extern thread_local bool swb_dispatch_parallel;
bool swb_profile_is_on();
void swb_prepare_shape(const btCollisionShape* shape);

namespace {

// Threads kept for the pairs: run(count, work) calls work(i) for every
// i < count on them and the caller, and returns when all are done.
class Pool {
public:
    void run(int count, const std::function<void(int)>& work, int threads) {
        start(threads - 1);
        {
            std::unique_lock<std::mutex> lock(m_lock);
            m_work = &work;
            m_count = count;
            m_next.store(0);
            m_busy = (int)m_threads.size();
            m_round++;
        }
        m_wake.notify_all();
        take();
        std::unique_lock<std::mutex> lock(m_lock);
        m_done.wait(lock, [this] { return m_busy == 0; });
        m_work = 0;
    }

    ~Pool() {
        {
            std::unique_lock<std::mutex> lock(m_lock);
            m_quit = true;
            m_round++;
        }
        m_wake.notify_all();
        for (size_t i = 0; i < m_threads.size(); i++) m_threads[i].join();
    }

private:
    void start(int wanted) {
        while ((int)m_threads.size() < wanted) {
            const unsigned now = m_round;
            m_threads.push_back(std::thread([this, now] { loop(now); }));
        }
    }

    void take() {
        for (;;) {
            const int i = m_next.fetch_add(1);
            if (i >= m_count) break;
            (*m_work)(i);
        }
    }

    void loop(unsigned seen) {
        for (;;) {
            {
                std::unique_lock<std::mutex> lock(m_lock);
                m_wake.wait(lock, [&] { return m_round != seen; });
                seen = m_round;
                if (m_quit) return;
            }
            take();
            std::unique_lock<std::mutex> lock(m_lock);
            if (--m_busy == 0) m_done.notify_one();
        }
    }

    std::vector<std::thread> m_threads;
    std::mutex m_lock;
    std::condition_variable m_wake, m_done;
    const std::function<void(int)>* m_work = 0;
    int m_count = 0;
    std::atomic<int> m_next{0};
    int m_busy = 0;
    unsigned m_round = 0;
    bool m_quit = false;
};

// What a pair did to the array of manifolds, in order.
struct ManifoldOp {
    btPersistentManifold* manifold;
    bool made;
};

class SwDispatcher;
thread_local std::vector<ManifoldOp>* pair_log = 0;

class SwDispatcher : public btCollisionDispatcher {
public:
    explicit SwDispatcher(btCollisionConfiguration* configuration) : btCollisionDispatcher(configuration) {}

    // btCollisionDispatcher::getNewManifold, but for the array.
    virtual btPersistentManifold* getNewManifold(const btCollisionObject* body0, const btCollisionObject* body1) {
        if (!m_parallel) return btCollisionDispatcher::getNewManifold(body0, body1);

        btScalar contactBreakingThreshold = (m_dispatcherFlags & btCollisionDispatcher::CD_USE_RELATIVE_CONTACT_BREAKING_THRESHOLD)
                                                ? btMin(body0->getCollisionShape()->getContactBreakingThreshold(gContactBreakingThreshold),
                                                        body1->getCollisionShape()->getContactBreakingThreshold(gContactBreakingThreshold))
                                                : gContactBreakingThreshold;

        btScalar contactProcessingThreshold = btMin(body0->getContactProcessingThreshold(), body1->getContactProcessingThreshold());

        void* mem;
        {
            std::lock_guard<std::mutex> lock(m_pools);
            mem = m_persistentManifoldPoolAllocator->allocate(sizeof(btPersistentManifold));
        }
        if (NULL == mem) {
            if ((m_dispatcherFlags & CD_DISABLE_CONTACTPOOL_DYNAMIC_ALLOCATION) == 0) {
                mem = btAlignedAlloc(sizeof(btPersistentManifold), 16);
            } else {
                btAssert(0);
                return 0;
            }
        }
        btPersistentManifold* manifold = new (mem) btPersistentManifold(body0, body1, 0, contactBreakingThreshold, contactProcessingThreshold);
        pair_log->push_back(ManifoldOp{manifold, true});
        return manifold;
    }

    // btCollisionDispatcher::releaseManifold: cleared now, out of the
    // array and freed in its turn.
    virtual void releaseManifold(btPersistentManifold* manifold) {
        if (!m_parallel) return btCollisionDispatcher::releaseManifold(manifold);
        clearManifold(manifold);
        pair_log->push_back(ManifoldOp{manifold, false});
    }

    virtual void* allocateCollisionAlgorithm(int size) {
        if (!m_parallel) return btCollisionDispatcher::allocateCollisionAlgorithm(size);
        void* mem;
        {
            std::lock_guard<std::mutex> lock(m_pools);
            mem = m_collisionAlgorithmPoolAllocator->allocate(size);
        }
        if (NULL == mem) return btAlignedAlloc(static_cast<size_t>(size), 16);
        return mem;
    }

    virtual void freeCollisionAlgorithm(void* ptr) {
        if (!m_parallel) return btCollisionDispatcher::freeCollisionAlgorithm(ptr);
        std::lock_guard<std::mutex> lock(m_pools);
        btCollisionDispatcher::freeCollisionAlgorithm(ptr);
    }

    virtual void dispatchAllCollisionPairs(btOverlappingPairCache* pairCache, const btDispatcherInfo& dispatchInfo, btDispatcher* dispatcher) {
        const int threads = m_threads;
        const int count = pairCache->getNumOverlappingPairs();
        if (threads <= 1 || count < 2 || swb_profile_is_on()) {
            btCollisionDispatcher::dispatchAllCollisionPairs(pairCache, dispatchInfo, dispatcher);
            return;
        }
        btBroadphasePair* pairs = pairCache->getOverlappingPairArrayPtr();
        // What the shapes keep and would make on first use, made now.
        for (int i = 0; i < count; i++) {
            swb_prepare_shape(static_cast<btCollisionObject*>(pairs[i].m_pProxy0->m_clientObject)->getCollisionShape());
            swb_prepare_shape(static_cast<btCollisionObject*>(pairs[i].m_pProxy1->m_clientObject)->getCollisionShape());
        }
        if ((int)m_logs.size() < count) m_logs.resize(count);
        for (int i = 0; i < count; i++) m_logs[i].clear();

        // btCollisionPairCallback::processOverlap for each pair.
        btNearCallback nearCallback = getNearCallback();
        const std::function<void(int)> work = [&](int i) {
            pair_log = &m_logs[i];
            swb_dispatch_parallel = true;
            (*nearCallback)(pairs[i], *this, dispatchInfo);
            swb_dispatch_parallel = false;
            pair_log = 0;
        };
        m_parallel = true;
        m_pool.run(count, work, threads);
        m_parallel = false;

        // The array, as Bullet's one thread leaves it.
        for (int i = 0; i < count; i++) {
            const std::vector<ManifoldOp>& log = m_logs[i];
            for (size_t k = 0; k < log.size(); k++) {
                btPersistentManifold* manifold = log[k].manifold;
                if (log[k].made) {
                    gNumManifold++;
                    manifold->m_index1a = m_manifoldsPtr.size();
                    m_manifoldsPtr.push_back(manifold);
                } else {
                    gNumManifold--;
                    int findIndex = manifold->m_index1a;
                    btAssert(findIndex < m_manifoldsPtr.size());
                    m_manifoldsPtr.swap(findIndex, m_manifoldsPtr.size() - 1);
                    m_manifoldsPtr[findIndex]->m_index1a = findIndex;
                    m_manifoldsPtr.pop_back();

                    manifold->~btPersistentManifold();
                    if (m_persistentManifoldPoolAllocator->validPtr(manifold)) {
                        m_persistentManifoldPoolAllocator->freeMemory(manifold);
                    } else {
                        btAlignedFree(manifold);
                    }
                }
            }
        }
    }

    // How many threads go through the pairs, the stepping one included.
    int m_threads = 1;

private:
    bool m_parallel = false;
    std::mutex m_pools;
    std::vector<std::vector<ManifoldOp> > m_logs;
    Pool m_pool;
};

}  // namespace

// The world's dispatcher (shim.cpp's swb_world_new).
btCollisionDispatcher* swb_new_dispatcher(btCollisionConfiguration* configuration) { return new SwDispatcher(configuration); }

// How many threads collide the pairs of a step, the stepping one included
// (1: as Bullet, one after the other). The same results either way.
void swb_dispatcher_set_threads(btCollisionDispatcher* dispatcher, int threads) {
    static_cast<SwDispatcher*>(dispatcher)->m_threads = threads < 1 ? 1 : (threads > 64 ? 64 : threads);
}
