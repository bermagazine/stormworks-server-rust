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
// One pair may take longer than all others together: a large vehicle on the
// ground, its hundreds of children against one mesh. The children of such a
// pair are shared out in their turn (swb_share_pair, mesh.cpp), and what each
// of them did to the array is put together in the children's order.
//
// Everything else a pair's algorithm writes is its own: its manifold's
// points, its children's algorithms and caches, the pair's m_algorithm.
// The contact callback (shim.cpp's contact_added) changes only the point.
// Bullet's own profile is not made for threads: while it is on, the pairs
// go one after the other as before.

#include "btBulletCollisionCommon.h"
#include "BulletCollision/BroadphaseCollision/btOverlappingPairCache.h"
#include "BulletCollision/CollisionDispatch/btCollisionDispatcher.h"
#include "BulletDynamics/Dynamics/btRigidBody.h"
#include "LinearMath/btPoolAllocator.h"

#ifdef _MSC_VER
#include <intrin.h>
#else
#include <x86intrin.h>
#endif

#include <algorithm>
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
        // One piece: the others are only woken if it is shared out.
        if (count < 2) {
            if (count == 1) work(0);
            return;
        }
        {
            std::unique_lock<std::mutex> lock(m_lock);
            m_work = &work;
            m_count = count;
            m_next.store(0);
            m_round++;
        }
        m_wake.notify_all();
        take(work, count);
        // Nothing is left to take: a thread that has not woken up yet is
        // not waited for (it finds no work and sleeps on), only those
        // still at a piece.
        std::unique_lock<std::mutex> lock(m_lock);
        m_work = 0;
        for (;;) {
            Shared* shared = 0;
            m_done.wait(lock, [&] { return m_busy == 0 || (shared = open()) != 0; });
            if (m_busy == 0) break;
            help(lock, *shared);
        }
    }

    // Called by a thread within its piece of a run: work(k) for every
    // k < count on it and on those that have nothing left to take of the
    // run, and returns when all are done.
    void share(int count, const std::function<void(int)>& work) {
        Shared shared;
        shared.work = &work;
        shared.count = count;
        {
            std::unique_lock<std::mutex> lock(m_lock);
            m_shared.push_back(&shared);
        }
        m_wake.notify_all();
        m_done.notify_one();
        shared.take();
        std::unique_lock<std::mutex> lock(m_lock);
        m_shared.erase(std::find(m_shared.begin(), m_shared.end(), &shared));
        m_helped.wait(lock, [&] { return shared.helpers == 0; });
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
    // The pieces of one piece (share). `helpers`, how many other threads
    // are at them, is the lock's.
    struct Shared {
        const std::function<void(int)>* work;
        int count;
        std::atomic<int> next{0};
        int helpers = 0;

        void take() {
            for (int i; (i = next.fetch_add(1)) < count;) (*work)(i);
        }
    };

    // One with pieces left; with the lock held.
    Shared* open() const {
        for (size_t i = 0; i < m_shared.size(); i++) {
            if (m_shared[i]->next.load() < m_shared[i]->count) return m_shared[i];
        }
        return 0;
    }

    void help(std::unique_lock<std::mutex>& lock, Shared& shared) {
        shared.helpers++;
        lock.unlock();
        shared.take();
        lock.lock();
        if (--shared.helpers == 0) m_helped.notify_all();
    }

    void start(int wanted) {
        while ((int)m_threads.size() < wanted) {
            const unsigned now = m_round;
            m_threads.push_back(std::thread([this, now] { loop(now); }));
        }
    }

    void take(const std::function<void(int)>& work, int count) {
        for (;;) {
            const int i = m_next.fetch_add(1);
            if (i >= count) break;
            work(i);
        }
    }

    void loop(unsigned seen) {
        std::unique_lock<std::mutex> lock(m_lock);
        for (;;) {
            Shared* shared = 0;
            m_wake.wait(lock, [&] { return m_round != seen || (shared = open()) != 0; });
            if (m_round == seen) {
                help(lock, *shared);
                continue;
            }
            seen = m_round;
            if (m_quit) return;
            if (!m_work) continue;
            const std::function<void(int)>* work = m_work;
            const int count = m_count;
            m_busy++;
            lock.unlock();
            take(*work, count);
            lock.lock();
            if (--m_busy == 0) m_done.notify_one();
        }
    }

    std::vector<std::thread> m_threads;
    std::mutex m_lock;
    std::condition_variable m_wake, m_done, m_helped;
    std::vector<Shared*> m_shared;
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

// How long the pair this thread is at took in the last sub-step, and from
// how long on its pieces are shared (in 16 ticks of the processor's
// counter: about a tenth of a millisecond).
thread_local unsigned pair_took = 0;
const unsigned LONG_PAIR = 20000;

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
        if (threads <= 1 || count < 1 || swb_profile_is_on()) {
            btCollisionDispatcher::dispatchAllCollisionPairs(pairCache, dispatchInfo, dispatcher);
            return;
        }
        btBroadphasePair* pairs = pairCache->getOverlappingPairArrayPtr();
        // What the shapes keep and would make on first use, made now. A
        // body's pairs mostly lie side by side.
        const btBroadphaseProxy *last0 = 0, *last1 = 0;
        for (int i = 0; i < count; i++) {
            if (pairs[i].m_pProxy0 != last0) {
                last0 = pairs[i].m_pProxy0;
                swb_prepare_shape(static_cast<btCollisionObject*>(last0->m_clientObject)->getCollisionShape());
            }
            if (pairs[i].m_pProxy1 != last1) {
                last1 = pairs[i].m_pProxy1;
                swb_prepare_shape(static_cast<btCollisionObject*>(last1->m_clientObject)->getCollisionShape());
            }
        }
        if ((int)m_logs.size() < count) m_logs.resize(count);
        for (int i = 0; i < count; i++) m_logs[i].clear();

        // btCollisionPairCallback::processOverlap for each pair.
        btNearCallback nearCallback = getNearCallback();
        order_pairs(pairs, count, threads);
        const std::function<void(int)> work = [&](int k) {
            const int i = m_order[k];
            pair_log = &m_logs[i];
            pair_took = Kept::of(pairs[i]).took;
            swb_dispatch_parallel = true;
            const bool was_empty = keeps_empty(pairs[i]);
            const unsigned long long began = __rdtsc();
            (*nearCallback)(pairs[i], *this, dispatchInfo);
            const unsigned empty = was_empty && keeps_empty(pairs[i]) ? m_step : 0;
            Kept::set(pairs[i], Kept{(unsigned)btMin((__rdtsc() - began) >> 4, 1ull << 30), empty});
            swb_dispatch_parallel = false;
            pair_took = 0;
            pair_log = 0;
        };
        m_parallel = true;
        m_pool.run((int)m_order.size(), work, threads);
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

    // Pieces of the pair this thread is at, side by side; what they do to
    // the array of manifolds is written down as if one after the other.
    void share(int count, const std::function<void(int)>& work) {
        static thread_local std::vector<std::vector<ManifoldOp> > kept;
        std::vector<std::vector<ManifoldOp> >& logs = kept;
        if ((int)logs.size() < count) logs.resize(count);
        const std::function<void(int)> piece = [&](int k) {
            std::vector<ManifoldOp>* const log = pair_log;
            const bool parallel = swb_dispatch_parallel;
            logs[k].clear();
            pair_log = &logs[k];
            swb_dispatch_parallel = true;
            work(k);
            swb_dispatch_parallel = parallel;
            pair_log = log;
        };
        m_shared_pairs++;
        m_pool.share(count, piece);
        for (int k = 0; k < count; k++) pair_log->insert(pair_log->end(), logs[k].begin(), logs[k].end());
    }

    // The step the sub-steps belong to (swb_dispatcher_new_step), not 0.
    unsigned m_step = 1;

    // How many times a pair's pieces were shared out, for the tests.
    std::atomic<int> m_shared_pairs{0};

    // How many threads go through the pairs, the stepping one included.
    int m_threads = 1;

    // work(i) for every i < count on those threads.
    void run(int count, const std::function<void(int)>& work) { m_pool.run(count, work, m_threads); }

private:
    // What a pair keeps of the last sub-step it was gone through in, in a
    // field that Bullet has no use of and copies with the pair: how long it
    // took, and the step if neither of its bodies moves within a step and
    // they did not touch, neither before nor after - until the next step
    // they then do not, and going through it again would change nothing (a
    // player's capsules and ghosts among a base's meshes).
    struct Kept {
        unsigned took, empty_in;
        static Kept of(const btBroadphasePair& pair) {
            const unsigned long long v = (unsigned long long)(uintptr_t)pair.m_internalInfo1;
            return Kept{(unsigned)v, (unsigned)(v >> 32)};
        }
        static void set(btBroadphasePair& pair, Kept k) { pair.m_internalInfo1 = (void*)(uintptr_t)((unsigned long long)k.empty_in << 32 | k.took); }
    };

    // Whether a step leaves a body where it is. One that stands or is
    // kinematic, with a mass, may still be pushed out of what it touches
    // (the solver's split impulse).
    static bool stays(const btCollisionObject* o) {
        if (!o->isStaticOrKinematicObject()) return false;
        const btRigidBody* body = o->hasContactResponse() ? btRigidBody::upcast(o) : 0;
        return !body || body->getInvMass() == 0;
    }

    static bool keeps_empty(const btBroadphasePair& pair) {
        if (!stays(static_cast<const btCollisionObject*>(pair.m_pProxy0->m_clientObject)) ||
            !stays(static_cast<const btCollisionObject*>(pair.m_pProxy1->m_clientObject)))
            return false;
        if (!pair.m_algorithm) return true;
        static thread_local btManifoldArray manifolds;
        manifolds.resizeNoInitialize(0);
        pair.m_algorithm->getAllContactManifolds(manifolds);
        for (int i = 0; i < manifolds.size(); i++) {
            if (manifolds[i]->getNumContacts() > 0) return false;
        }
        return true;
    }

    // The pairs to go through, in the order they are begun in: those that
    // took long in the last sub-step before all others, the longest first,
    // so that no thread is left alone with one of them at the end.
    void order_pairs(const btBroadphasePair* pairs, int count, int threads) {
        unsigned long long all = 0;
        for (int i = 0; i < count; i++) all += Kept::of(pairs[i]).took;
        const unsigned many = (unsigned)btMin(all / (threads * 16) + 1, 1ull << 30);
        m_order.clear();
        for (int i = 0; i < count; i++) {
            const Kept k = Kept::of(pairs[i]);
            if (k.took >= many && k.empty_in != m_step) m_order.push_back(i);
        }
        std::sort(m_order.begin(), m_order.end(), [&](int a, int b) {
            const unsigned x = Kept::of(pairs[a]).took, y = Kept::of(pairs[b]).took;
            return x != y ? x > y : a < b;
        });
        for (int i = 0; i < count; i++) {
            const Kept k = Kept::of(pairs[i]);
            if (k.took < many && k.empty_in != m_step) m_order.push_back(i);
        }
    }

    std::vector<int> m_order;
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

// A step begins (shim.cpp's swb_world_step): what is not moved by the
// simulation may have been moved since the last.
void swb_dispatcher_new_step(btCollisionDispatcher* dispatcher) {
    unsigned& step = static_cast<SwDispatcher*>(dispatcher)->m_step;
    if (++step == 0) step = 1;
}

// Whether the pair this thread is at is worth more threads (mesh.cpp), and
// its pieces on them: work(k) for every k < count, side by side.
bool swb_pair_is_long() { return pair_took >= LONG_PAIR; }
void swb_share_pair(btDispatcher* dispatcher, int count, const std::function<void(int)>& work) { static_cast<SwDispatcher*>(dispatcher)->share(count, work); }

int swb_dispatcher_shared_pairs(btDispatcher* dispatcher) { return static_cast<SwDispatcher*>(dispatcher)->m_shared_pairs; }

// The same threads for the solver (islands.cpp).
int swb_dispatcher_threads(btDispatcher* dispatcher) { return static_cast<SwDispatcher*>(dispatcher)->m_threads; }
void swb_dispatcher_run(btDispatcher* dispatcher, int count, const std::function<void(int)>& work) { static_cast<SwDispatcher*>(dispatcher)->run(count, work); }
