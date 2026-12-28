// The solver of a sub-step (btDiscreteDynamicsWorld::solveConstraints with
// btSimulationIslandManager::buildAndProcessIslands and the world's island
// callback), its groups solved side by side, with the same results as
// Bullet's one thread.
//
// Bullet sorts the constraints and the contacts by their islands (bodies
// that touch or are joined), gathers whole islands until a group has more
// than m_minimumSolverBatchSize of them, and solves the groups one after
// the other. The groups made here are the same ones, each with its bodies,
// contacts and constraints in Bullet's order. A group shares no moving
// body with another, and what its solving writes is its own: its bodies'
// velocities and companion ids, its contacts' impulses, its constraints.
// Bodies that no island moves may be in several. Those that stand and have
// no mass are only read; a kinematic one, and one that stands and has a mass
// (a bomb put on nothing), gets a solver body as the moving ones do, its
// companion id and velocities written: groups with one in common go one
// after the other on one thread. Each thread has a solver of its own, which
// keeps nothing from group to group but its memory.
//
// Bullet's sorts look the island up through both bodies at every
// comparison, and its callback goes through all constraints for every
// island. Here the islands' numbers are written down once and sorted with
// their contact or constraint by the same quicksort (so equal ones end in
// the same order), and the constraints are gone through once.

#include "btBulletDynamicsCommon.h"
#include "BulletCollision/CollisionDispatch/btCollisionDispatcher.h"
#include "BulletCollision/CollisionDispatch/btSimulationIslandManager.h"

#include <algorithm>
#include <functional>
#include <vector>

int swb_dispatcher_threads(btDispatcher* dispatcher);
void swb_dispatcher_run(btDispatcher* dispatcher, int count, const std::function<void(int)>& work);
bool swb_profile_is_on();

namespace {

template <typename T>
struct Tagged {
    int island;
    T* item;
};

struct ByIsland {
    template <typename T>
    bool operator()(const Tagged<T>& a, const Tagged<T>& b) const {
        return a.island < b.island;
    }
};

// getIslandId, btGetConstraintIslandId.
int island_of(const btCollisionObject* a, const btCollisionObject* b) {
    return a->getIslandTag() >= 0 ? a->getIslandTag() : b->getIslandTag();
}

// What is solved together: from where to where in the lists.
struct Group {
    int body, bodies, manifold, manifolds, constraint, constraints;
};

// A body of a contact or a constraint in a group that is written to and may
// be in other groups (written_by_many).
struct Shared {
    const btCollisionObject* body;
    int group;
};

// getOrInitSolverBody makes a solver body of every kinematic body and of
// every one with a mass; of these only the moving ones are of one island.
bool written_by_many(const btCollisionObject* o) {
    if (!o->isStaticOrKinematicObject()) return false;
    if (o->isKinematicObject()) return true;
    const btRigidBody* body = btRigidBody::upcast(o);
    return body && body->getInvMass() != 0;
}

// Fewer contacts and constraints than this are solved before another
// thread would have woken up.
const int WORTH_SHARING = 64;

}  // namespace

// Kept from step to step, so that a step allocates nothing.
struct SwIslands {
    btAlignedObjectArray<Tagged<btPersistentManifold> > tagged_manifolds;
    btAlignedObjectArray<Tagged<btTypedConstraint> > tagged_constraints;
    std::vector<btCollisionObject*> bodies;
    std::vector<btPersistentManifold*> manifolds;
    std::vector<btTypedConstraint*> constraints;
    std::vector<Group> groups;
    std::vector<Shared> shared;
    // The first of the groups each has to go with, and the groups sorted by
    // the pieces they make: piece p is order[pieces[p]..pieces[p + 1]].
    std::vector<int> lead, load, order, pieces;
};

SwIslands* swb_islands_new() { return new SwIslands(); }
void swb_islands_free(SwIslands* s) { delete s; }

// Solves a sub-step's constraints and contacts; false (and nothing done)
// when Bullet's own way is wanted.
bool swb_islands_solve(SwIslands* s, btDiscreteDynamicsWorld* world, const btContactSolverInfo& info) {
    btSimulationIslandManager* manager = world->getSimulationIslandManager();
    btDispatcher* dispatcher = world->getDispatcher();
    if (swb_profile_is_on() || !manager->getSplitIslands()) return false;

    s->tagged_constraints.resizeNoInitialize(world->getNumConstraints());
    for (int i = 0; i < world->getNumConstraints(); i++) {
        btTypedConstraint* c = world->getConstraint(i);
        s->tagged_constraints[i].island = island_of(&c->getRigidBodyA(), &c->getRigidBodyB());
        s->tagged_constraints[i].item = c;
    }
    s->tagged_constraints.quickSort(ByIsland());

    // btSimulationIslandManager::buildIslands.
    btUnionFind& sets = manager->getUnionFind();
    sets.sortIslands();
    const int elements = sets.getNumElements();
    btCollisionObjectArray& objects = world->getCollisionObjectArray();
    for (int start = 0, end; start < elements; start = end) {
        const int island = sets.getElement(start).m_id;
        bool sleeping = true;
        for (end = start; end < elements && sets.getElement(end).m_id == island; end++) {
            const btCollisionObject* o = objects[sets.getElement(end).m_sz];
            if (o->getIslandTag() == island && (o->getActivationState() == ACTIVE_TAG || o->getActivationState() == DISABLE_DEACTIVATION)) sleeping = false;
        }
        for (int i = start; i < end; i++) {
            btCollisionObject* o = objects[sets.getElement(i).m_sz];
            if (o->getIslandTag() != island) continue;
            if (sleeping) {
                o->setActivationState(ISLAND_SLEEPING);
            } else if (o->getActivationState() == ISLAND_SLEEPING) {
                o->setActivationState(WANTS_DEACTIVATION);
                o->setDeactivationTime(0.f);
            }
        }
    }
    s->tagged_manifolds.resizeNoInitialize(0);
    const int touching = dispatcher->getNumManifolds();
    for (int i = 0; i < touching; i++) {
        btPersistentManifold* m = dispatcher->getManifoldByIndexInternal(i);
        const btCollisionObject* a = m->getBody0();
        const btCollisionObject* b = m->getBody1();
        // (One that felled a tree in the sub-step before has no bodies left.)
        if (!(a && a->getActivationState() != ISLAND_SLEEPING) && !(b && b->getActivationState() != ISLAND_SLEEPING)) continue;
        if (a->isKinematicObject() && a->getActivationState() != ISLAND_SLEEPING && a->hasContactResponse()) b->activate();
        if (b->isKinematicObject() && b->getActivationState() != ISLAND_SLEEPING && b->hasContactResponse()) a->activate();
        if (!dispatcher->needsResponse(a, b)) continue;
        Tagged<btPersistentManifold> t;
        t.island = island_of(a, b);
        t.item = m;
        s->tagged_manifolds.push_back(t);
    }

    // btSimulationIslandManager::buildAndProcessIslands with
    // InplaceSolverIslandCallback::processIsland.
    s->tagged_manifolds.quickSort(ByIsland());
    s->bodies.clear();
    s->manifolds.clear();
    s->constraints.clear();
    s->groups.clear();
    s->shared.clear();
    const auto share = [&](const btCollisionObject* a, const btCollisionObject* b) {
        if (written_by_many(a)) s->shared.push_back(Shared{a, (int)s->groups.size()});
        if (written_by_many(b)) s->shared.push_back(Shared{b, (int)s->groups.size()});
    };
    Group group = {0, 0, 0, 0, 0, 0};
    const auto close = [&]() {
        group.bodies = (int)s->bodies.size() - group.body;
        group.manifolds = (int)s->manifolds.size() - group.manifold;
        group.constraints = (int)s->constraints.size() - group.constraint;
        if (group.bodies + group.manifolds + group.constraints > 0) s->groups.push_back(group);
        group.body = (int)s->bodies.size();
        group.manifold = (int)s->manifolds.size();
        group.constraint = (int)s->constraints.size();
    };
    int manifold = 0, constraint = 0;
    for (int start = 0, end; start < elements; start = end) {
        const int island = sets.getElement(start).m_id;
        const size_t first = s->bodies.size();
        bool sleeping = true;
        for (end = start; end < elements && sets.getElement(end).m_id == island; end++) {
            btCollisionObject* o = objects[sets.getElement(end).m_sz];
            s->bodies.push_back(o);
            if (o->isActive()) sleeping = false;
        }
        const int from = manifold;
        while (manifold < s->tagged_manifolds.size() && s->tagged_manifolds[manifold].island == island) manifold++;
        if (sleeping) {
            s->bodies.resize(first);
            continue;
        }
        for (int i = from; i < manifold; i++) {
            btPersistentManifold* m = s->tagged_manifolds[i].item;
            s->manifolds.push_back(m);
            share(m->getBody0(), m->getBody1());
        }
        while (constraint < s->tagged_constraints.size() && s->tagged_constraints[constraint].island < island) constraint++;
        for (; constraint < s->tagged_constraints.size() && s->tagged_constraints[constraint].island == island; constraint++) {
            btTypedConstraint* c = s->tagged_constraints[constraint].item;
            s->constraints.push_back(c);
            share(&c->getRigidBodyA(), &c->getRigidBodyB());
        }
        const int size = (int)s->constraints.size() - group.constraint + (int)s->manifolds.size() - group.manifold;
        if (info.m_minimumSolverBatchSize <= 1 || size > info.m_minimumSolverBatchSize) close();
    }
    close();

    const auto solve = [&](const Group& g, btConstraintSolver* solver) {
        solver->solveGroup(g.bodies ? &s->bodies[g.body] : 0, g.bodies, g.manifolds ? &s->manifolds[g.manifold] : 0, g.manifolds,
                           g.constraints ? &s->constraints[g.constraint] : 0, g.constraints, info, 0, dispatcher);
    };
    const int count = (int)s->groups.size();
    const int work = (int)(s->manifolds.size() + s->constraints.size());
    if (count < 2 || work < WORTH_SHARING || swb_dispatcher_threads(dispatcher) < 2) {
        for (int i = 0; i < count; i++) solve(s->groups[i], world->getConstraintSolver());
        return true;
    }
    s->lead.resize(count);
    for (int i = 0; i < count; i++) s->lead[i] = i;
    const auto lead = [&](int g) {
        while (s->lead[g] != g) g = s->lead[g];
        return g;
    };
    std::sort(s->shared.begin(), s->shared.end(), [](const Shared& a, const Shared& b) { return std::less<const btCollisionObject*>()(a.body, b.body); });
    for (size_t i = 1; i < s->shared.size(); i++) {
        if (s->shared[i].body != s->shared[i - 1].body) continue;
        const int a = lead(s->shared[i].group), b = lead(s->shared[i - 1].group);
        s->lead[btMax(a, b)] = btMin(a, b);
    }
    // The largest first: the last to end is what the step waits for.
    s->load.assign(count, 0);
    s->order.resize(count);
    for (int i = 0; i < count; i++) {
        s->lead[i] = lead(i);
        s->load[s->lead[i]] += s->groups[i].manifolds + s->groups[i].constraints;
        s->order[i] = i;
    }
    std::sort(s->order.begin(), s->order.end(), [&](int i, int j) {
        const int a = s->lead[i], b = s->lead[j];
        return a == b ? i < j : s->load[a] != s->load[b] ? s->load[a] > s->load[b] : a < b;
    });
    s->pieces.clear();
    for (int i = 0; i < count; i++) {
        if (i == 0 || s->lead[s->order[i]] != s->lead[s->order[i - 1]]) s->pieces.push_back(i);
    }
    s->pieces.push_back(count);
    swb_dispatcher_run(dispatcher, (int)s->pieces.size() - 1, [&](int p) {
        static thread_local btSequentialImpulseConstraintSolver solver;
        for (int i = s->pieces[p]; i < s->pieces[p + 1]; i++) solve(s->groups[s->order[i]], &solver);
    });
    return true;
}
