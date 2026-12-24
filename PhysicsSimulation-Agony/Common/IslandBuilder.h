#pragma once
#include "ScratchStorage/ScratchPool.h"

#include "Types/Dense.h"

#include <cstdint>
#include <span>

namespace PS_AGONY_COMMON
{
    // Builds islands of Dynamic bodies.
    // Usage per physics step: reset() once, step(edges) any number of times, finalize() when islands are needed.
    class IslandBuilder
    {
        ScratchSpan<int32_t> parentArray;  // Local DSU (index - dynBegin).
        ScratchSpan<uint32_t> rootToId;    // Local root -> island id (finalize scratch).

        IndexRange dynamicRange;
        uint32_t islandCount = 0;
    public:
        static constexpr uint32_t NO_ISLAND = ~0u;

        struct BodyContext
        {
            IndexRange dynamicRange;
            size_t count; // bodySoA.getCount().

            uint32_t* islandIdPtr;

            BodyContext(
                IndexRange dynamicRange,
                size_t count,
                uint32_t* islandIdPtr
            ) :
                dynamicRange(dynamicRange),
                count(count),
                islandIdPtr(islandIdPtr)
            {}
        };

        // Preparation before the first step: every Dynamic body is its own set.
        // Sets islandId of non-Dynamic bodies to NO_ISLAND. Islands are stale until finalize().
        void reset(const BodyContext& context, ScratchPool& scratchPool);

        // Unites bodies of the given edges. Incremental: can be called repeatedly after reset().
        // Edges with a non-Dynamic body are ignored.
        void step(std::span<const DensePair> edges) noexcept;

        // O(n). Fills bodies.islandId (0..K-1 for Dynamic) and ends the build: call reset() before the next step().
        // Island ids are ordered by DSU root index (deterministic, not stable between steps).
        void finalize(const BodyContext& context, ScratchPool& scratchPool);

        uint32_t getIslandCount() const noexcept { return islandCount; }
    private:
        // Iterative path halving. Valid for both roots and non-roots.
        uint32_t find(uint32_t x) noexcept;

        void unite(uint32_t a, uint32_t b) noexcept;
    };
}