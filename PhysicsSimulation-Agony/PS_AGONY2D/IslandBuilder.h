#pragma once
#include "PS_AGONY2D/Objects/SoA/BodySoA.h"
#include "PS_AGONY2D/ScratchPool.h"

#include <cstdint>
#include <span>

namespace PS_AGONY2D
{
    // Builds islands of Dynamic bodies.
    // Usage per physics step: reset() once, step(edges) any number of times, finalize() when islands are needed.
    class IslandBuilder
    {
        ScratchPool* scratchPoolPtr = nullptr;

        TypedScratch<int32_t> parentArray;  // Local DSU (index - dynBegin).
        TypedScratch<uint32_t> rootToId;    // Local root -> island id (finalize scratch).
        TypedScratch<uint32_t> startArray;
        TypedScratch<uint32_t> membersArray; // Global body indices.

        IndexRange dynamicRange;
        uint32_t islandCount = 0;
    public:
        static constexpr uint32_t NO_ISLAND = ~0u;

        void setScratchPool(ScratchPool& scratchPool);

        // Preparation before the first step: every Dynamic body is its own set.
        // Sets islandId of non-Dynamic bodies to NO_ISLAND. Islands are stale until finalize().
        void reset(BodySoA& bodies);

        // Unites bodies of the given edges. Incremental: can be called repeatedly after reset().
        // Edges with a non-Dynamic body are ignored.
        void step(std::span<const ObjectPair> edges) noexcept;

        // O(n). Fills bodies.islandId (0..K-1 for Dynamic) and the island member lists.
        // Island ids are ordered by DSU root index (deterministic, not stable between steps).
        // Does not modify the DSU: step() may continue afterwards.
        void finalize(BodySoA& bodies);

        uint32_t getIslandCount() const noexcept { return islandCount; }
    private:
        // Iterative path halving. Valid for both roots and non-roots.
        uint32_t find(uint32_t x) noexcept;

        void unite(uint32_t a, uint32_t b) noexcept;
    };
}