// The standing trees of the world (reference/notes/damage_weapons.md 2.12).
//
// The original gives every tree of a 500 m cell near a vehicle a static
// body (sub_1404B8970): a btCapsuleShape about Y of radius 0.5, friction
// 0.5, group 2 and mask 125 as any static body's. A cell may hold thousands
// and a world hundreds of cells, so here a tree of such a cell gets its body
// when something that moves comes near it, before the step, and loses it
// when nothing is near any more; rays meet the trees without a body all the
// same, tested as Bullet tests a body of the world (SwTrees::ray).

#ifndef SW_TREES_H
#define SW_TREES_H

#include "btBulletDynamicsCommon.h"

#include <stdint.h>
#include <unordered_map>
#include <vector>

// A tree's user value: this bit, the cell's number from bit 20 on, the
// tree's place in its cell below.
const uint64_t SW_TREE = (uint64_t)1 << 61;

inline bool sw_is_tree(uint64_t user) { return (user >> 61) == 1; }

class SwTrees {
public:
    SwTrees(btDiscreteDynamicsWorld* world);
    ~SwTrees();

    // The eight ways a tree leans, a row-major matrix each: a tree has the
    // one of its place in the cell (sub_1404B8970: `& 7`).
    void set_leans(const double* rows);
    // A cell's trees are solid from now on: four numbers each, the middle
    // of the capsule and the height of its cylinder, no height for one that
    // is not there. `x`, `z`: the cell's place in steps of 500 m.
    void add_cell(uint32_t number, int x, int z, const double* trees, int count);
    void remove_cell(uint32_t number);
    // A tree that fell.
    void remove(uint64_t user);
    // The bodies of the trees near what moves, for the step to come.
    void prepare(const btAlignedObjectArray<btRigidBody*>& moving, const std::vector<btCollisionObject*>& ghosts);
    // The segment against the trees that have no body. `tree` is the one
    // asked about while the callback is, and after it the one of the
    // closest hit if that is a tree.
    void ray(const btVector3& from, const btVector3& to, btCollisionWorld::RayResultCallback& result, uint64_t& tree) const;
    // What a ray's callback has for a hit on such a tree.
    const btCollisionObject* stand_in() const { return m_stand_in; }

    int bodies() const { return (int)m_live.size(); }
    // Where a tree's body stands; false for none.
    bool place(uint64_t user, double* centre) const;

    // The trees the last step's sub-steps felled.
    std::vector<uint64_t> felled;

private:
    struct Tree {
        btVector3 centre;
        double half;
        btRigidBody* body;
    };
    struct Cell {
        uint32_t number;
        int x, z;
        std::vector<Tree> trees;
        // The box about its trees, and how far one reaches from its middle
        // along x or z.
        btVector3 low, high;
        double reach;
        // Its trees by squares of SQUARE metres: those of square i are
        // order[start[i]..start[i + 1]].
        std::vector<uint32_t> start, order;
    };

    // A box in which no standing tree was without a body when `change` was
    // what m_change is.
    struct Clear {
        btVector3 low, high;
        uint32_t change;
    };

    template <class F>
    void cells_over(const btVector3& low, const btVector3& high, F f) const;
    void near(const btVector3& low, const btVector3& high, Clear* clear);
    void make(Cell& c, uint32_t tree);
    void drop(btRigidBody* body);
    Tree* find(uint64_t user) const;

    btDiscreteDynamicsWorld* m_world;
    std::unordered_map<uint64_t, Cell*> m_cells;
    std::unordered_map<uint32_t, Cell*> m_numbers;
    std::vector<uint64_t> m_live;
    // Counts what may leave a standing tree without a body: a cell added, a
    // body taken away. By the moving bodies' places in their list, the box
    // each was last found clear in.
    uint32_t m_change;
    std::vector<Clear> m_clear;
    btMatrix3x3 m_leans[8];
    btCollisionShape* m_stand_shape;
    btRigidBody* m_stand_in;
    btBroadphaseProxy m_proxy;
    uint32_t m_tick;
};

#endif
