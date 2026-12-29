// The standing trees of the world: see trees.h.

#include "trees.h"

#include "BulletCollision/CollisionShapes/btCapsuleShape.h"

#include <math.h>

namespace {

const double RADIUS = 0.5;
const double FRICTION = 0.5;
const int GROUP = btBroadphaseProxy::StaticFilter;  // 2
const int MASK = 127 ^ btBroadphaseProxy::StaticFilter;

const double CELL = 500.0;
const double SQUARE = 16.0;
const int SQUARES = 32;
// More than any tree reaches out of its cell.
const double OUT = 10.0;
// No cell is this many from the middle of the world.
const double FARTHEST = 1e9;

// Over what a body moves in a step, for what the step itself gives it.
const double SPARE = 1.0;
// How far about that a body's surroundings are looked at: while it stays
// within and no tree is there, they need not be looked at again.
const double AHEAD = 2.0;
// Nor is it looked for farther than this about a body: one that goes 6 km in
// a second is past a tree between two sub-steps, and at a thousand times that
// every tree of the world would be near it.
const double FASTEST = 100.0;
// A tree keeps its body while something that is not static is this near;
// each is looked at every so many steps.
const double KEPT = 3.0;
const uint32_t LOOK = 64;

uint64_t key_of(int x, int z) { return ((uint64_t)(uint32_t)x << 32) | (uint32_t)z; }

// Not cast to int: a place may be anything, no number and infinity included.
double cell_of(double v) { return floor(v / CELL + 0.5); }

int square_of(double from_edge) {
    const double s = floor(from_edge / SQUARE);
    return s >= SQUARES ? SQUARES - 1 : s > 0 ? (int)s : 0;
}

bool numbers(const btVector3& v) { return isfinite(v.x()) && isfinite(v.y()) && isfinite(v.z()); }

// The part of the segment within the box, cut from t0..t1.
bool cut(const btVector3& from, const btVector3& along, const btVector3& low, const btVector3& high, double& t0, double& t1) {
    for (int i = 0; i < 3; i++) {
        if (along[i] == 0) {
            if (from[i] < low[i] || from[i] > high[i]) return false;
            continue;
        }
        double a = (low[i] - from[i]) / along[i], b = (high[i] - from[i]) / along[i];
        if (a > b) btSwap(a, b);
        if (a > t0) t0 = a;
        if (b < t1) t1 = b;
        if (t0 > t1) return false;
    }
    return true;
}

struct Beside : public btBroadphaseAabbCallback {
    bool found;
    Beside() : found(false) {}
    virtual bool process(const btBroadphaseProxy* proxy) {
        const btCollisionObject* o = static_cast<const btCollisionObject*>(proxy->m_clientObject);
        found = found || o->getInternalType() == btCollisionObject::CO_GHOST_OBJECT || !o->isStaticObject();
        return !found;
    }
};

}  // namespace

SwTrees::SwTrees(btDiscreteDynamicsWorld* world) : m_world(world), m_change(1), m_tick(0) {
    for (int i = 0; i < 8; i++) m_leans[i].setIdentity();
    m_stand_shape = new btCapsuleShape(RADIUS, 1);
    m_stand_in = new btRigidBody(btRigidBody::btRigidBodyConstructionInfo(0, 0, m_stand_shape));
    m_stand_in->setUserPointer((void*)(uintptr_t)SW_TREE);
    m_proxy.m_clientObject = m_stand_in;
    m_proxy.m_collisionFilterGroup = GROUP;
    m_proxy.m_collisionFilterMask = MASK;
}

SwTrees::~SwTrees() {
    while (!m_numbers.empty()) remove_cell(m_numbers.begin()->first);
    delete m_stand_in;
    delete m_stand_shape;
}

void SwTrees::set_leans(const double* rows) {
    for (int i = 0; i < 8; i++, rows += 9) m_leans[i].setValue(rows[0], rows[1], rows[2], rows[3], rows[4], rows[5], rows[6], rows[7], rows[8]);
}

void SwTrees::add_cell(uint32_t number, int x, int z, const double* trees, int count) {
    remove_cell(number);
    Cell* c = new Cell;
    c->number = number;
    c->x = x;
    c->z = z;
    c->low.setValue(BT_LARGE_FLOAT, BT_LARGE_FLOAT, BT_LARGE_FLOAT);
    c->high = -c->low;
    c->reach = 0;
    c->trees.resize(count);
    c->order.resize(count);
    c->start.assign(SQUARES * SQUARES + 1, 0);
    const double x0 = x * CELL - CELL / 2, z0 = z * CELL - CELL / 2;
    std::vector<uint32_t> square(count);
    for (int i = 0; i < count; i++, trees += 4) {
        Tree& t = c->trees[i];
        t.centre.setValue(trees[0], trees[1], trees[2]);
        t.half = trees[3] * 0.5;
        t.body = 0;
        square[i] = square_of(t.centre.z() - z0) * SQUARES + square_of(t.centre.x() - x0);
        c->start[square[i] + 1]++;
        if (!(t.half > 0)) continue;
        const btVector3 up = m_leans[i & 7].getColumn(1).absolute() * t.half;
        const btVector3 extent = up + btVector3(RADIUS, RADIUS, RADIUS);
        c->low.setMin(t.centre - extent);
        c->high.setMax(t.centre + extent);
        // Its middle may be as far out of its square as its foot is from it.
        c->reach = btMax(c->reach, btMax(up.x(), up.z()) + btMax(extent.x(), extent.z()));
    }
    for (int i = 0; i < SQUARES * SQUARES; i++) c->start[i + 1] += c->start[i];
    std::vector<uint32_t> next(c->start.begin(), c->start.end() - 1);
    for (int i = 0; i < count; i++) c->order[next[square[i]]++] = i;
    m_cells[key_of(x, z)] = c;
    m_change++;
    m_numbers[number] = c;
}

void SwTrees::remove_cell(uint32_t number) {
    std::unordered_map<uint32_t, Cell*>::iterator found = m_numbers.find(number);
    if (found == m_numbers.end()) return;
    Cell* c = found->second;
    size_t kept = 0;
    for (size_t i = 0; i < m_live.size(); i++) {
        if ((uint32_t)((m_live[i] & ~SW_TREE) >> 20) == number) {
            drop(c->trees[m_live[i] & 0xFFFFF].body);
        } else {
            m_live[kept++] = m_live[i];
        }
    }
    m_live.resize(kept);
    m_cells.erase(key_of(c->x, c->z));
    m_numbers.erase(found);
    delete c;
}

SwTrees::Tree* SwTrees::find(uint64_t user) const {
    std::unordered_map<uint32_t, Cell*>::const_iterator found = m_numbers.find((uint32_t)((user & ~SW_TREE) >> 20));
    const uint32_t tree = user & 0xFFFFF;
    return found == m_numbers.end() || tree >= found->second->trees.size() ? 0 : &found->second->trees[tree];
}

bool SwTrees::place(uint64_t user, double* centre) const {
    const Tree* t = find(user);
    if (!t) return false;
    for (int i = 0; i < 3; i++) centre[i] = t->centre[i];
    return true;
}

void SwTrees::remove(uint64_t user) {
    Tree* t = find(user);
    if (!t) return;
    t->half = 0;
    if (!t->body) return;
    drop(t->body);
    t->body = 0;
    for (size_t i = 0; i < m_live.size(); i++) {
        if (m_live[i] == user) {
            m_live[i] = m_live.back();
            m_live.pop_back();
            break;
        }
    }
}

// sub_1404B8970 -> sub_1400FDDE0 -> sub_1400FD420, added with no group or
// mask of its own (btDiscreteDynamicsWorld::addRigidBody's for a static).
void SwTrees::make(Cell& c, uint32_t tree) {
    Tree& t = c.trees[tree];
    btCapsuleShape* shape = new btCapsuleShape(RADIUS, t.half * 2);
    btRigidBody::btRigidBodyConstructionInfo info(0, 0, shape);
    info.m_friction = FRICTION;
    info.m_restitution = 0;
    info.m_startWorldTransform = btTransform(m_leans[tree & 7], t.centre);
    btRigidBody* body = new btRigidBody(info);
    const uint64_t user = SW_TREE | (uint64_t)c.number << 20 | tree;
    body->setUserPointer((void*)(uintptr_t)user);
    body->setSleepingThresholds(0.4, 0.5);
    m_world->addRigidBody(body, GROUP, MASK);
    t.body = body;
    m_live.push_back(user);
}

void SwTrees::drop(btRigidBody* body) {
    btCollisionShape* shape = body->getCollisionShape();
    m_change++;
    m_world->removeRigidBody(body);
    delete body;
    delete shape;
}

template <class F>
void SwTrees::cells_over(const btVector3& low, const btVector3& high, F f) const {
    const double x0 = cell_of(low.x() - OUT), x1 = cell_of(high.x() + OUT), z0 = cell_of(low.z() - OUT), z1 = cell_of(high.z() + OUT);
    // Past what the loop below can count, too.
    const bool far = !(x0 > -FARTHEST && x1 < FARTHEST && z0 > -FARTHEST && z1 < FARTHEST);
    if (far || !((x1 - x0 + 1) * (z1 - z0 + 1) <= (double)m_cells.size())) {
        for (std::unordered_map<uint64_t, Cell*>::const_iterator i = m_cells.begin(); i != m_cells.end(); ++i) f(*i->second);
        return;
    }
    for (int x = (int)x0; x <= (int)x1; x++) {
        for (int z = (int)z0; z <= (int)z1; z++) {
            std::unordered_map<uint64_t, Cell*>::const_iterator found = m_cells.find(key_of(x, z));
            if (found != m_cells.end()) f(*found->second);
        }
    }
}

// Gives the standing trees in the box their bodies. `clear` (or 0) becomes
// the box grown by AHEAD if no other tree in that is without one. A box that
// is no box (a body whose place is no number) is beside no tree.
void SwTrees::near(const btVector3& inner_low, const btVector3& inner_high, Clear* clear) {
    if (!numbers(inner_low) || !numbers(inner_high)) return;
    btVector3 low = inner_low, high = inner_high;
    bool others = false;
    if (clear) {
        const btVector3 ahead(AHEAD, AHEAD, AHEAD);
        low -= ahead;
        high += ahead;
        clear->change = 0;
        // The same cells in the same order.
        if (cell_of(low.x() - OUT) != cell_of(inner_low.x() - OUT) || cell_of(high.x() + OUT) != cell_of(inner_high.x() + OUT) ||
            cell_of(low.z() - OUT) != cell_of(inner_low.z() - OUT) || cell_of(high.z() + OUT) != cell_of(inner_high.z() + OUT)) {
            low = inner_low;
            high = inner_high;
            clear = 0;
        }
    }
    cells_over(low, high, [&](Cell& c) {
        if (!TestAabbAgainstAabb2(low, high, c.low, c.high)) return;
        const double x0 = c.x * CELL - CELL / 2, z0 = c.z * CELL - CELL / 2;
        const int from = square_of(low.x() - c.reach - x0), to = square_of(high.x() + c.reach - x0);
        const int last = square_of(high.z() + c.reach - z0);
        for (int row = square_of(low.z() - c.reach - z0); row <= last; row++) {
            for (uint32_t k = c.start[row * SQUARES + from]; k < c.start[row * SQUARES + to + 1]; k++) {
                const Tree& t = c.trees[c.order[k]];
                if (t.body || !(t.half > 0)) continue;
                const btVector3 reach(c.reach, t.half + RADIUS, c.reach);
                const btVector3 tree_high = t.centre + reach, tree_low = t.centre - reach;
                const auto beside = [&](const btVector3& l, const btVector3& h) {
                    return tree_high.x() < l.x() || tree_low.x() > h.x() || tree_high.z() < l.z() || tree_low.z() > h.z() || tree_high.y() < l.y() || tree_low.y() > h.y();
                };
                if (beside(low, high)) continue;
                if (clear && beside(inner_low, inner_high)) {
                    others = true;
                    continue;
                }
                make(c, c.order[k]);
            }
        }
    });
    if (clear && !others) {
        clear->low = low;
        clear->high = high;
        clear->change = m_change;
    }
}

void SwTrees::prepare(const btAlignedObjectArray<btRigidBody*>& moving, const std::vector<btCollisionObject*>& ghosts) {
    felled.clear();
    if (m_cells.empty()) return;
    m_tick++;
    btVector3 low, high;
    m_clear.resize(moving.size(), Clear());
    for (int i = 0; i < moving.size(); i++) {
        const btRigidBody* b = moving[i];
        const btBroadphaseProxy* p = b->getBroadphaseHandle();
        if (!b->isActive() || !p || !(p->m_collisionFilterGroup & MASK) || !(p->m_collisionFilterMask & GROUP)) continue;
        b->getAabb(low, high);
        const double far = SPARE + btMin(FASTEST, (b->getLinearVelocity().length() + b->getAngularVelocity().length() * (high - low).length() * 0.5) / 60);
        const btVector3 margin(far, far, far);
        low -= margin;
        high += margin;
        Clear& clear = m_clear[i];
        if (clear.change == m_change && low.x() >= clear.low.x() && low.y() >= clear.low.y() && low.z() >= clear.low.z() && high.x() <= clear.high.x() &&
            high.y() <= clear.high.y() && high.z() <= clear.high.z())
            continue;
        near(low, high, &clear);
    }
    for (size_t i = 0; i < ghosts.size(); i++) {
        ghosts[i]->getCollisionShape()->getAabb(ghosts[i]->getWorldTransform(), low, high);
        const btVector3 margin(SPARE, SPARE, SPARE);
        near(low - margin, high + margin, 0);
    }
    for (size_t i = m_tick % LOOK; i < m_live.size(); i += LOOK) {
        Tree* t = find(m_live[i]);
        const btVector3 extent = m_leans[m_live[i] & 7].getColumn(1).absolute() * t->half + btVector3(RADIUS + KEPT, RADIUS + KEPT, RADIUS + KEPT);
        Beside beside;
        m_world->getBroadphase()->aabbTest(t->centre - extent, t->centre + extent, beside);
        if (!beside.found) {
            drop(t->body);
            t->body = 0;
            m_live[i] = m_live.back();
            m_live.pop_back();
        }
    }
}

void SwTrees::ray(const btVector3& from, const btVector3& to, btCollisionWorld::RayResultCallback& result, uint64_t& tree) const {
    if (m_cells.empty() || !numbers(from) || !numbers(to) || !result.needsCollision(const_cast<btBroadphaseProxy*>(&m_proxy))) return;
    btVector3 low = from, high = from;
    low.setMin(to);
    high.setMax(to);
    const btVector3 along = to - from;
    const double flat2 = along.x() * along.x() + along.z() * along.z();
    const btTransform start(btMatrix3x3::getIdentity(), from), end(btMatrix3x3::getIdentity(), to);
    cells_over(low, high, [&](Cell& c) {
        double t0 = 0, t1 = result.m_closestHitFraction;
        if (!cut(from, along, c.low, c.high, t0, t1)) return;
        const double x0 = c.x * CELL - CELL / 2, z0 = c.z * CELL - CELL / 2;
        const double za = from.z() + along.z() * t0, zb = from.z() + along.z() * t1;
        const int last = square_of(btMax(za, zb) + c.reach - z0);
        for (int row = square_of(btMin(za, zb) - c.reach - z0); row <= last; row++) {
            // The part of the segment within reach of the row's trees.
            double a = t0, b = t1;
            if (along.z() != 0) {
                double ra = (row == 0 ? -BT_LARGE_FLOAT : (z0 + row * SQUARE - c.reach - from.z()) / fabs(along.z()));
                double rb = (row == SQUARES - 1 ? BT_LARGE_FLOAT : (z0 + (row + 1) * SQUARE + c.reach - from.z()) / fabs(along.z()));
                if (along.z() < 0) {
                    const double r = -ra;
                    ra = -rb;
                    rb = r;
                }
                a = btMax(a, ra);
                b = btMin(b, rb);
                if (a > b) continue;
            }
            const double xa = from.x() + along.x() * a, xb = from.x() + along.x() * b;
            const int first = square_of(btMin(xa, xb) - c.reach - x0), beyond = square_of(btMax(xa, xb) + c.reach - x0) + 1;
            for (uint32_t k = c.start[row * SQUARES + first]; k < c.start[row * SQUARES + beyond]; k++) {
                const uint32_t i = c.order[k];
                const Tree& t = c.trees[i];
                if (t.body || !(t.half > 0)) continue;
                const double beside = along.x() * (t.centre.z() - from.z()) - along.z() * (t.centre.x() - from.x());
                if (beside * beside > c.reach * c.reach * flat2) continue;
                const btVector3 extent = m_leans[i & 7].getColumn(1).absolute() * t.half + btVector3(RADIUS, RADIUS, RADIUS);
                double e0 = 0, e1 = result.m_closestHitFraction;
                if (!cut(from, along, t.centre - extent, t.centre + extent, e0, e1)) continue;
                btCapsuleShape shape(RADIUS, t.half * 2);
                const uint64_t kept = tree;
                const btScalar before = result.m_closestHitFraction;
                tree = SW_TREE | (uint64_t)c.number << 20 | i;
                m_world->rayTestSingle(start, end, m_stand_in, &shape, btTransform(m_leans[i & 7], t.centre), result);
                if (!(result.m_closestHitFraction < before)) tree = kept;
            }
        }
    });
}
