#pragma once
#include "PS_AGONY2D/Types/Types.h"
#include "PS_AGONY2D/ContainerUtilities.h"

#include <cstdint>
#include <span>

// TODO: Use scratch storage for solving planner's internal data. Make ScratchPool thread-safe.
namespace PS_AGONY2D
{
    // Wave and worker schedule for one solver's constraint set.
    struct SolvingPlan
    {
        struct Pass
        {
            size_t begin = 0;
            size_t size = 0;
        };

        std::vector<size_t> flatIndices;
        std::vector<Pass> passOffsets;
        size_t workerCount = 0;
        // Passes beginning at or after this flat index run serially and may share bodies between SIMD lanes.
        size_t serialTailBegin = SIZE_MAX;

        void print() const;

        [[nodiscard]] double computeEfficiency() const;
        [[nodiscard]] bool validateNoCrossing(std::span<const ObjectPair> collisions, IndexRange claimRange, IndexRange staticRange) const;
        [[nodiscard]] size_t getMemoryUsage() const;
        [[nodiscard]] size_t getWorkerCount() const noexcept { return workerCount; }
        [[nodiscard]] size_t getSerialTailBegin() const noexcept { return serialTailBegin; }
        [[nodiscard]] std::span<const size_t> getFlatIndices() const noexcept { return flatIndices; }
        [[nodiscard]] std::span<const Pass> getPassOffsets() const noexcept { return passOffsets; }
    };

    // Planning engine with reusable scratch buffers. Not reentrant on the same instance.
    // The claimRange parameter is the index range of non-static bodies.
    // The hasStaticStaticPairs parameter allows skipping the static-static filtering when it is known to be unneeded.
    class SolvingPlanner
    {
    private:
        struct GroupPair
        {
            uint32_t a;
            uint32_t b;
        };

        std::vector<size_t> pending;
        std::vector<size_t> halfClaimed;
        std::vector<size_t> nextPending;
        std::vector<uint8_t> claimOwner;
        std::vector<std::vector<size_t>> workerQueues;

        std::vector<size_t> workerLoad;
        std::vector<size_t> wavePool;
        std::vector<size_t> simdRetry;

        std::vector<GroupPair> groupPairs;
        std::vector<size_t> adjacencyOffsets;
        std::vector<size_t> adjacencyCursor;
        std::vector<uint32_t> adjacencyTargets;
        std::vector<uint8_t> groupWorker;
        std::vector<size_t> workerGroupCount;
        std::vector<size_t> seeds;
        std::vector<size_t> bfsQueue;
        std::vector<uint8_t> waveClaim;
        std::vector<size_t> interiorPending;
        std::vector<size_t> boundaryPending;

        void buildSchedulable(std::span<const ObjectPair> collisions, IndexRange claimRange, IndexRange staticRange, bool hasStaticStaticPairs, uint32_t groupShift);
        template <bool UseShift>
        void planGreedy(SolvingPlan& outPlan, std::span<const ObjectPair> collisions, IndexRange claimRange, IndexRange staticRange, bool hasStaticStaticPairs, size_t workerCount, uint32_t groupShift);
        void partitionGroups(size_t groupCount, size_t workerCount);
    public:
        SolvingPlanner() = default;
        ~SolvingPlanner() = default;

        SolvingPlanner(const SolvingPlanner&) = delete;
        SolvingPlanner& operator=(const SolvingPlanner&) = delete;
        SolvingPlanner(SolvingPlanner&&) = delete;
        SolvingPlanner& operator=(SolvingPlanner&&) = delete;

        // Per-thread shared instance.
        static SolvingPlanner& threadLocal()
        {
            thread_local SolvingPlanner instance;
            return instance;
        }

        void planStandardExecution(
            SolvingPlan& outPlan,
            std::span<const ObjectPair> collisions,
            IndexRange claimRange,
            IndexRange staticRange,
            bool hasStaticStaticPairs,
            size_t workerCount);

        void planSimdAwareExecution(
            SolvingPlan& outPlan,
            std::span<const ObjectPair> collisions,
            IndexRange claimRange,
            IndexRange staticRange,
            bool hasStaticStaticPairs,
            size_t workerCount,
            size_t chunkSize);

        void planCacheLineAwareExecution(
            SolvingPlan& outPlan,
            std::span<const ObjectPair> collisions,
            IndexRange claimRange,
            IndexRange staticRange,
            bool hasStaticStaticPairs,
            size_t workerCount,
            size_t bodyStrideBytes);

        void planCacheSharingAwareExecution(
            SolvingPlan& outPlan,
            std::span<const ObjectPair> collisions,
            IndexRange claimRange,
            IndexRange staticRange,
            bool hasStaticStaticPairs,
            size_t workerCount,
            size_t bodyStrideBytes);

        void planSingleStandardExecution(
            SolvingPlan& outPlan,
            std::span<const ObjectDenseIndex> objects,
            IndexRange claimRange,
            IndexRange staticRange,
            bool hasStaticStaticPairs,
            size_t workerCount);

        [[nodiscard]] size_t getMemoryUsage() const;
    };
}