#include "SolvingPlanner.h"

#include "Ecstasy/Core/Portability.h"

#include "PS_AGONY2D/ContainerUtilities.h"
#include "PS_AGONY2D/Profiling/TracyProfiler.h"

#include <algorithm>
#include <bit>
#include <iomanip>
#include <iostream>
#include <new>
#include <numeric>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace PS_AGONY2D
{
    using Pass = SolvingPlan::Pass;

    namespace
    {
        constexpr uint8_t UNOWNED = -1;
        constexpr size_t MAX_WORKERS = 255;
        constexpr size_t TARGET_SLACK_PERCENT = 115;
        constexpr size_t MIN_WAVE_SIZE_PER_WORKER = 32;

        uint64_t hashGroupPair(uint32_t lo, uint32_t hi)
        {
            uint64_t key = (static_cast<uint64_t>(lo) << 32) | static_cast<uint64_t>(hi);
            key = (~key) + (key << 21);
            key = key ^ (key >> 24);
            key = (key + (key << 3)) + (key << 8);
            key = key ^ (key >> 14);
            key = (key + (key << 2)) + (key << 4);
            key = key ^ (key >> 28);
            return key;
        }

        void beginPlan(SolvingPlan& outPlan, size_t workerCount, size_t collisionCount)
        {
            if (workerCount > MAX_WORKERS)
                throw std::invalid_argument("SolvingPlanner: workerCount must not exceed 255.");

            outPlan.workerCount = workerCount;
            outPlan.flatIndices.clear();
            outPlan.flatIndices.reserve(collisionCount);
            outPlan.passOffsets.clear();
            outPlan.serialTailBegin = SIZE_MAX;
        }

        // A wave too small to pay for its synchronization is replaced by a serial one holding all pending work.
        void collapseSmallWave(SolvingPlan& outPlan, std::vector<std::vector<size_t>>& queues, const std::vector<size_t>& pending, std::vector<size_t>& nextPending)
        {
            size_t waveSize = 0;
            for (const auto& queue : queues)
                waveSize += queue.size();

            if (waveSize >= MIN_WAVE_SIZE_PER_WORKER * queues.size())
                return;

            for (auto& queue : queues)
                queue.clear();

            queues[0].assign(pending.begin(), pending.end());
            nextPending.clear();
            outPlan.serialTailBegin = outPlan.flatIndices.size();
        }

        void appendWave(SolvingPlan& outPlan, const std::vector<std::vector<size_t>>& queues, size_t workerCount, size_t waveStartPass)
        {
            TRACY_SCOPE_NC("Append to flatIndices", PS_AGONY2D::Profiling::Color::Magenta);
            for (size_t w = 0; w < workerCount; w++)
            {
                Pass& pass = outPlan.passOffsets[waveStartPass + w];
                pass.begin = outPlan.flatIndices.size();
                pass.size = queues[w].size();
                outPlan.flatIndices.insert(outPlan.flatIndices.end(), queues[w].begin(), queues[w].end());
            }
        }

        size_t leastLoadedWorker(const size_t* ECSTASY_RESTRICT load, size_t count)
        {
            size_t best = 0;
            size_t bestLoad = load[0];
            for (size_t i = 1; i < count; ++i)
            {
                const size_t current = load[i];
                if (current < bestLoad)
                {
                    bestLoad = current;
                    best = i;
                }
            }
            return best;
        }

        uint32_t cacheGroupShift(size_t bodyStrideBytes, size_t cacheLineBytes)
        {
            const size_t bodiesPerLine = std::max<size_t>(1, cacheLineBytes / bodyStrideBytes);
            return static_cast<uint32_t>(std::bit_width(bodiesPerLine - 1));
        }

        inline bool isStatic(ObjectDenseIndex bodyIndex, IndexRange staticRange) noexcept
        {
            return static_cast<ObjectDenseIndex>(bodyIndex - staticRange.begin) < staticRange.size();
        }

        struct GroupMap
        {
            size_t base;
            size_t count;
            uint32_t shift;

            [[nodiscard]] uint32_t operator()(size_t body) const noexcept
            {
                return static_cast<uint32_t>((body >> shift) - base);
            }
        };

        GroupMap makeGroupMap(IndexRange range, uint32_t shift) noexcept
        {
            const size_t size = static_cast<size_t>(range.size());
            if (size == 0)
                return { 0, 0, shift };

            const size_t first = static_cast<size_t>(range.begin) >> shift;
            const size_t last = (static_cast<size_t>(range.begin) + size - 1) >> shift;
            return { first, last - first + 1, shift };
        }
    }

    void SolvingPlanner::buildSchedulable(std::span<const ObjectPair> collisions, IndexRange claimRange, IndexRange staticRange, bool hasStaticStaticPairs, uint32_t groupShift)
    {
        const size_t collisionCount = collisions.size();
        const GroupMap map = makeGroupMap(claimRange, groupShift);
        groupPairs.resize(collisionCount);
        pending.clear();
        pending.reserve(collisionCount);

        const ObjectPair* ECSTASY_RESTRICT collisionsPtr = collisions.data();
        GroupPair* ECSTASY_RESTRICT pairsPtr = groupPairs.data();

        for (size_t i = 0; i < collisionCount; i++)
        {
            const ObjectPair& c = collisionsPtr[i];
            const bool aStatic = isStatic(c.a, staticRange);
            const bool bStatic = isStatic(c.b, staticRange);

            if (hasStaticStaticPairs && aStatic && bStatic)
                continue;

            const size_t ownerA = static_cast<size_t>(aStatic ? c.b : c.a);
            const size_t ownerB = static_cast<size_t>(bStatic ? c.a : c.b);
            pairsPtr[i] = { map(ownerA), map(ownerB) };
            pending.push_back(i);
        }
    }

    template <bool UseShift>
    void SolvingPlanner::planGreedy(
        SolvingPlan& outPlan,
        std::span<const ObjectPair> collisions,
        IndexRange claimRange,
        IndexRange staticRange,
        bool hasStaticStaticPairs,
        size_t workerCount,
        uint32_t groupShift)
    {
        beginPlan(outPlan, workerCount, collisions.size());

        const GroupMap map = makeGroupMap(claimRange, groupShift);
        if (collisions.empty() || workerCount == 0 || map.count == 0)
            return;

        const size_t collisionCount = collisions.size();
        const size_t groupCount = map.count;

        groupPairs.resize(collisionCount);
        claimOwner.assign(groupCount, UNOWNED);
        workerQueues.resize(workerCount);
        workerLoad.assign(workerCount, 0);
        pending.clear();

        const ObjectPair* ECSTASY_RESTRICT collisionsPtr = collisions.data();
        GroupPair* ECSTASY_RESTRICT pairsPtr = groupPairs.data();
        uint8_t* ECSTASY_RESTRICT owners = claimOwner.data();
        size_t* ECSTASY_RESTRICT loads = workerLoad.data();

        const auto toGroup = [map](size_t body) -> uint32_t
            {
                if constexpr (UseShift)
                    return map(body);
                else
                    return static_cast<uint32_t>(body - map.base);
            };

        const auto pass1Item = [&](auto first, size_t idx, uint32_t ga, uint32_t gb)
            {
                const uint8_t ownerA = owners[ga];
                const uint8_t ownerB = owners[gb];

                if (ownerA == ownerB)
                {
                    size_t worker;
                    if (ownerA == UNOWNED)
                    {
                        worker = leastLoadedWorker(loads, workerCount);
                        owners[ga] = static_cast<uint8_t>(worker);
                        owners[gb] = static_cast<uint8_t>(worker);
                    }
                    else
                    {
                        worker = ownerA;
                    }

                    workerQueues[worker].push_back(idx);
                    loads[worker]++;
                }
                else
                {
                    if constexpr (decltype(first)::value)
                        pairsPtr[idx] = GroupPair{ ga, gb };

                    auto& vec = (ownerA == UNOWNED || ownerB == UNOWNED) ? halfClaimed : nextPending;
                    vec.push_back(idx);
                }
            };

        for (bool first = true; first || !pending.empty(); first = false)
        {
            const size_t waveStartPass = outPlan.passOffsets.size();
            outPlan.passOffsets.resize(waveStartPass + workerCount, Pass{ 0, 0 });

            std::fill_n(loads, workerCount, size_t(0));
            std::fill_n(owners, groupCount, UNOWNED);
            halfClaimed.clear();
            nextPending.clear();

            for (auto& queue : workerQueues)
                queue.clear();

            {
                TRACY_SCOPE_NC("Pass1", PS_AGONY2D::Profiling::Color::Cyan);
                if (first)
                {
                    for (size_t i = 0; i < collisionCount; i++)
                    {
                        const ObjectPair& c = collisionsPtr[i];
                        const bool aStatic = isStatic(c.a, staticRange);
                        const bool bStatic = isStatic(c.b, staticRange);

                        if (hasStaticStaticPairs && aStatic && bStatic)
                            continue;

                        const size_t bodyA = static_cast<size_t>(aStatic ? c.b : c.a);
                        const size_t bodyB = static_cast<size_t>(bStatic ? c.a : c.b);
                        pass1Item(std::true_type{}, i, toGroup(bodyA), toGroup(bodyB));
                    }
                }
                else
                {
                    for (size_t idx : pending)
                    {
                        const GroupPair g = pairsPtr[idx];
                        pass1Item(std::false_type{}, idx, g.a, g.b);
                    }
                }
            }

            {
                TRACY_SCOPE_NC("Pass2", PS_AGONY2D::Profiling::Color::Yellow);
                for (size_t idx : halfClaimed)
                {
                    const GroupPair g = pairsPtr[idx];
                    const uint8_t ownerA = owners[g.a];
                    const uint8_t ownerB = owners[g.b];

                    if (ownerA != UNOWNED && ownerB != UNOWNED && ownerA != ownerB)
                    {
                        nextPending.push_back(idx);
                        continue;
                    }

                    const uint8_t worker = std::min(ownerA, ownerB);
                    workerQueues[worker].push_back(idx);
                    loads[worker]++;
                    owners[g.a] = worker;
                    owners[g.b] = worker;
                }
            }

            if (!first)
                collapseSmallWave(outPlan, workerQueues, pending, nextPending);

            appendWave(outPlan, workerQueues, workerCount, waveStartPass);
            pending.swap(nextPending);

            if (first && outPlan.flatIndices.empty())
                outPlan.passOffsets.clear();
        }
    }

    void SolvingPlanner::planStandardExecution(
        SolvingPlan& outPlan,
        std::span<const ObjectPair> collisions,
        IndexRange claimRange,
        IndexRange staticRange,
        bool hasStaticStaticPairs,
        size_t workerCount)
    {
        planGreedy<false>(outPlan, collisions, claimRange, staticRange, hasStaticStaticPairs, workerCount, 0);
    }

    void SolvingPlanner::planCacheLineAwareExecution(
        SolvingPlan& outPlan,
        std::span<const ObjectPair> collisions,
        IndexRange claimRange,
        IndexRange staticRange,
        bool hasStaticStaticPairs,
        size_t workerCount,
        size_t bodyStrideBytes)
    {
        if (bodyStrideBytes == 0)
        {
            beginPlan(outPlan, workerCount, 0);
            return;
        }

        planGreedy<true>(outPlan, collisions, claimRange, staticRange, hasStaticStaticPairs, workerCount,
            cacheGroupShift(bodyStrideBytes, std::hardware_destructive_interference_size));
    }

    void SolvingPlanner::planSimdAwareExecution(
        SolvingPlan& outPlan,
        std::span<const ObjectPair> collisions,
        IndexRange claimRange,
        IndexRange staticRange,
        bool hasStaticStaticPairs,
        size_t workerCount,
        size_t chunkSize)
    {
        beginPlan(outPlan, workerCount, collisions.size());

        if (chunkSize == 0)
            throw std::invalid_argument("SolvingPlanner: chunkSize must not be zero.");

        const size_t bodySlots = makeGroupMap(claimRange, 0).count;
        if (collisions.empty() || workerCount == 0 || bodySlots == 0)
            return;

        buildSchedulable(collisions, claimRange, staticRange, hasStaticStaticPairs, 0);

        claimOwner.assign(bodySlots, UNOWNED);
        workerQueues.resize(workerCount);
        workerLoad.assign(workerCount, 0);

        const GroupPair* ECSTASY_RESTRICT pairsPtr = groupPairs.data();
        uint8_t* ECSTASY_RESTRICT owners = claimOwner.data();
        size_t* ECSTASY_RESTRICT loads = workerLoad.data();

        const auto tryPlace = [&](size_t idx, size_t worker)
            {
                const GroupPair g = pairsPtr[idx];
                auto& queue = workerQueues[worker];
                const size_t size = queue.size();

                for (size_t i = size - size % chunkSize; i < size; ++i)
                {
                    const GroupPair p = pairsPtr[queue[i]];
                    if (g.a == p.a || g.a == p.b || g.b == p.a || g.b == p.b)
                        return false;
                }

                queue.push_back(idx);
                loads[worker]++;
                owners[g.a] = static_cast<uint8_t>(worker);
                owners[g.b] = static_cast<uint8_t>(worker);
                return true;
            };

        while (!pending.empty())
        {
            const size_t waveStartPass = outPlan.passOffsets.size();
            outPlan.passOffsets.resize(waveStartPass + workerCount, Pass{ 0, 0 });

            std::fill_n(loads, workerCount, size_t(0));
            std::fill_n(owners, bodySlots, UNOWNED);
            nextPending.clear();

            for (auto& queue : workerQueues)
                queue.clear();

            wavePool.assign(pending.begin(), pending.end());

            while (true)
            {
                bool placedAny = false;
                halfClaimed.clear();
                simdRetry.clear();

                {
                    TRACY_SCOPE_NC("Pass1", PS_AGONY2D::Profiling::Color::Cyan);
                    for (size_t idx : wavePool)
                    {
                        const GroupPair g = pairsPtr[idx];
                        const uint8_t ownerA = owners[g.a];
                        const uint8_t ownerB = owners[g.b];

                        if (ownerA == ownerB)
                        {
                            const size_t worker = ownerA == UNOWNED ? leastLoadedWorker(loads, workerCount) : ownerA;
                            if (tryPlace(idx, worker))
                                placedAny = true;
                            else
                                simdRetry.push_back(idx);
                        }
                        else
                        {
                            auto& vec = (ownerA == UNOWNED || ownerB == UNOWNED) ? halfClaimed : nextPending;
                            vec.push_back(idx);
                        }
                    }
                }

                {
                    TRACY_SCOPE_NC("Pass2", PS_AGONY2D::Profiling::Color::Yellow);
                    for (size_t idx : halfClaimed)
                    {
                        const GroupPair g = pairsPtr[idx];
                        const uint8_t ownerA = owners[g.a];
                        const uint8_t ownerB = owners[g.b];

                        if (ownerA != UNOWNED && ownerB != UNOWNED && ownerA != ownerB)
                        {
                            nextPending.push_back(idx);
                            continue;
                        }

                        if (tryPlace(idx, std::min(ownerA, ownerB)))
                            placedAny = true;
                        else
                            simdRetry.push_back(idx);
                    }
                }

                if (!placedAny || simdRetry.empty())
                {
                    nextPending.insert(nextPending.end(), simdRetry.begin(), simdRetry.end());
                    break;
                }

                wavePool.swap(simdRetry);
            }

            collapseSmallWave(outPlan, workerQueues, pending, nextPending);
            appendWave(outPlan, workerQueues, workerCount, waveStartPass);
            pending.swap(nextPending);
        }
    }

    void SolvingPlanner::partitionGroups(size_t groupCount, size_t workerCount)
    {
        groupWorker.assign(groupCount, UNOWNED);
        workerGroupCount.assign(workerCount, 0);

        if (workerCount == 1)
        {
            std::fill(groupWorker.begin(), groupWorker.end(), uint8_t(0));
            return;
        }

        seeds.resize(groupCount);
        std::iota(seeds.begin(), seeds.end(), size_t(0));

        uint32_t seedRng = 1234;
        for (size_t i = seeds.size() - 1; i > 0; --i)
        {
            seedRng = seedRng * 1664525u + 1013904223u;
            std::swap(seeds[i], seeds[seedRng % (i + 1)]);
        }

        bfsQueue.clear();

        const size_t targetSize = std::max<size_t>(1, (groupCount * TARGET_SLACK_PERCENT + 50 * workerCount) / (100 * workerCount));

        for (size_t w = 0; w < workerCount && w < groupCount; ++w)
        {
            const size_t seedGroup = seeds[w];
            groupWorker[seedGroup] = static_cast<uint8_t>(w);
            workerGroupCount[w]++;
            bfsQueue.push_back(seedGroup);
        }

        for (size_t head = 0; head < bfsQueue.size(); ++head)
        {
            const size_t node = bfsQueue[head];

            const uint8_t w = groupWorker[node];
            if (workerGroupCount[w] >= targetSize)
                continue;

            for (size_t i = adjacencyOffsets[node]; i < adjacencyOffsets[node + 1]; ++i)
            {
                const uint32_t neighbor = adjacencyTargets[i];
                if (groupWorker[neighbor] == UNOWNED)
                {
                    groupWorker[neighbor] = w;
                    workerGroupCount[w]++;
                    bfsQueue.push_back(neighbor);
                }
            }
        }

        for (size_t g = 0; g < groupCount; ++g)
        {
            if (groupWorker[g] != UNOWNED)
                continue;

            const size_t smallest = leastLoadedWorker(workerGroupCount.data(), workerCount);
            groupWorker[g] = static_cast<uint8_t>(smallest);
            workerGroupCount[smallest]++;
        }
    }

    void SolvingPlanner::planCacheSharingAwareExecution(
        SolvingPlan& outPlan,
        std::span<const ObjectPair> collisions,
        IndexRange claimRange,
        IndexRange staticRange,
        bool hasStaticStaticPairs,
        size_t workerCount,
        size_t bodyStrideBytes)
    {
        beginPlan(outPlan, workerCount, collisions.size());

        if (collisions.empty() || workerCount == 0 || bodyStrideBytes == 0)
            return;

        const uint32_t groupShift = cacheGroupShift(bodyStrideBytes, std::hardware_destructive_interference_size);
        const size_t groupCount = makeGroupMap(claimRange, groupShift).count;
        if (groupCount == 0)
            return;

        buildSchedulable(collisions, claimRange, staticRange, hasStaticStaticPairs, groupShift);

        adjacencyOffsets.assign(groupCount + 1, 0);
        for (size_t idx : pending)
        {
            const GroupPair g = groupPairs[idx];
            if (g.a != g.b)
            {
                adjacencyOffsets[g.a + 1]++;
                adjacencyOffsets[g.b + 1]++;
            }
        }
        std::partial_sum(adjacencyOffsets.begin(), adjacencyOffsets.end(), adjacencyOffsets.begin());

        adjacencyTargets.resize(adjacencyOffsets[groupCount]);
        adjacencyCursor.assign(adjacencyOffsets.begin(), adjacencyOffsets.end() - 1);
        for (size_t idx : pending)
        {
            const GroupPair g = groupPairs[idx];
            if (g.a != g.b)
            {
                adjacencyTargets[adjacencyCursor[g.a]++] = g.b;
                adjacencyTargets[adjacencyCursor[g.b]++] = g.a;
            }
        }

        partitionGroups(groupCount, workerCount);

        waveClaim.assign(groupCount, UNOWNED);
        workerQueues.resize(workerCount);

        const GroupPair* ECSTASY_RESTRICT pairsPtr = groupPairs.data();
        const uint8_t* ECSTASY_RESTRICT partition = groupWorker.data();
        uint8_t* ECSTASY_RESTRICT claims = waveClaim.data();

        while (!pending.empty())
        {
            const size_t waveStartPass = outPlan.passOffsets.size();
            outPlan.passOffsets.resize(waveStartPass + workerCount, Pass{ 0, 0 });

            nextPending.clear();
            halfClaimed.clear();
            interiorPending.clear();
            boundaryPending.clear();
            std::fill_n(claims, groupCount, UNOWNED);

            for (auto& queue : workerQueues)
                queue.clear();

            for (size_t idx : pending)
            {
                const GroupPair g = pairsPtr[idx];
                auto& vec = partition[g.a] == partition[g.b] ? interiorPending : boundaryPending;
                vec.push_back(idx);
            }

            for (size_t idx : interiorPending)
            {
                const GroupPair g = pairsPtr[idx];
                const uint8_t chosen = partition[g.a];

                workerQueues[chosen].push_back(idx);
                claims[g.a] = chosen;
                claims[g.b] = chosen;
            }

            for (size_t idx : boundaryPending)
            {
                const GroupPair g = pairsPtr[idx];
                const uint8_t ownerA = claims[g.a];
                const uint8_t ownerB = claims[g.b];

                uint8_t chosen;
                if (ownerA == ownerB && ownerA != UNOWNED)
                {
                    chosen = ownerA;
                }
                else if (ownerA == UNOWNED && ownerB == UNOWNED)
                {
                    const uint32_t lo = std::min(g.a, g.b);
                    const uint32_t hi = std::max(g.a, g.b);
                    chosen = (hashGroupPair(lo, hi) & 1) == 0 ? partition[lo] : partition[hi];
                }
                else
                {
                    halfClaimed.push_back(idx);
                    continue;
                }

                workerQueues[chosen].push_back(idx);
                claims[g.a] = chosen;
                claims[g.b] = chosen;
            }

            for (size_t idx : halfClaimed)
            {
                const GroupPair g = pairsPtr[idx];
                const uint8_t ownerA = claims[g.a];
                const uint8_t ownerB = claims[g.b];

                if (ownerA != UNOWNED && ownerB != UNOWNED && ownerA != ownerB)
                {
                    nextPending.push_back(idx);
                    continue;
                }

                const uint8_t chosen = std::min(ownerA, ownerB);
                workerQueues[chosen].push_back(idx);
                claims[g.a] = chosen;
                claims[g.b] = chosen;
            }

            collapseSmallWave(outPlan, workerQueues, pending, nextPending);
            appendWave(outPlan, workerQueues, workerCount, waveStartPass);
            pending.swap(nextPending);
        }
    }

    void SolvingPlanner::planSingleStandardExecution(
        SolvingPlan& outPlan,
        const std::vector<ObjectDenseIndex>& objects,
        IndexRange claimRange,
        IndexRange staticRange,
        bool hasStaticStaticPairs,
        size_t workerCount)
    {
        beginPlan(outPlan, workerCount, objects.size());

        if (objects.empty() || workerCount == 0)
            return;

        const uint32_t groupShift = cacheGroupShift(sizeof(Real), std::hardware_destructive_interference_size);
        const GroupMap map = makeGroupMap(claimRange, groupShift);
        if (map.count == 0)
            return;

        const size_t groupCount = map.count;
        const size_t objectCount = objects.size();
        const ObjectDenseIndex* ECSTASY_RESTRICT objectsPtr = objects.data();

        adjacencyOffsets.assign(groupCount + 1, 0);
        size_t* ECSTASY_RESTRICT offsets = adjacencyOffsets.data();

        size_t schedulable = 0;
        for (size_t i = 0; i < objectCount; i++)
        {
            const ObjectDenseIndex body = objectsPtr[i];
            if (hasStaticStaticPairs && isStatic(body, staticRange))
                continue;

            offsets[map(body) + 1]++;
            schedulable++;
        }

        if (schedulable == 0)
            return;

        std::partial_sum(offsets, offsets + groupCount + 1, offsets);

        outPlan.passOffsets.resize(workerCount);
        size_t group = 0;
        for (size_t w = 0; w < workerCount; w++)
        {
            const size_t target = schedulable * (w + 1) / workerCount;
            const size_t groupEnd = (w + 1 == workerCount)
                ? groupCount
                : static_cast<size_t>(std::lower_bound(offsets + group, offsets + groupCount, target) - offsets);

            Pass& pass = outPlan.passOffsets[w];
            pass.begin = offsets[group];
            pass.size = offsets[groupEnd] - offsets[group];
            group = groupEnd;
        }

        adjacencyCursor.assign(offsets, offsets + groupCount);
        size_t* ECSTASY_RESTRICT cursor = adjacencyCursor.data();

        outPlan.flatIndices.resize(schedulable);
        size_t* ECSTASY_RESTRICT flat = outPlan.flatIndices.data();

        for (size_t i = 0; i < objectCount; i++)
        {
            const ObjectDenseIndex body = objectsPtr[i];
            if (hasStaticStaticPairs && isStatic(body, staticRange))
                continue;

            flat[cursor[map(body)]++] = i;
        }
    }

    void SolvingPlan::print() const
    {
        const size_t numWaves = (passOffsets.empty() ? 0 : passOffsets.size() / workerCount);
        const int colWidth = 6;

        std::cout << std::setw(colWidth) << " ";
        for (size_t wave = 0; wave < numWaves; ++wave)
            std::cout << std::setw(colWidth) << ("Wv" + std::to_string(wave));
        std::cout << "\n";

        for (size_t worker = 0; worker < workerCount; ++worker)
        {
            std::cout << std::setw(colWidth - 1) << ("Wk" + std::to_string(worker)) << " ";
            for (size_t wave = 0; wave < numWaves; ++wave)
            {
                const size_t idx = wave * workerCount + worker;
                if (idx < passOffsets.size())
                    std::cout << std::setw(colWidth) << passOffsets[idx].size;
                else
                    std::cout << std::setw(colWidth) << "-";
            }
            std::cout << "\n";
        }
    }

    double SolvingPlan::computeEfficiency() const
    {
        if (workerCount == 0 || flatIndices.empty())
            return 0.0;

        const size_t numWaves = passOffsets.size() / workerCount;
        size_t capacity = 0;

        for (size_t wave = 0; wave < numWaves; ++wave)
        {
            size_t waveMax = 0;
            for (size_t w = 0; w < workerCount; ++w)
                waveMax = std::max<size_t>(waveMax, passOffsets[wave * workerCount + w].size);
            capacity += waveMax * workerCount;
        }

        if (capacity == 0)
            return 0.0;

        return static_cast<double>(flatIndices.size()) / static_cast<double>(capacity) * 100.0;
    }

    bool SolvingPlan::validateNoCrossing(std::span<const ObjectPair> collisions, IndexRange claimRange, IndexRange staticRange) const
    {
        if (workerCount == 0)
            return passOffsets.empty();

        const size_t numWaves = passOffsets.size() / workerCount;
        std::vector<int32_t> bodyOwner(static_cast<size_t>(claimRange.size()), -1);
        std::vector<uint8_t> scheduled(collisions.size(), 0);

        for (size_t wave = 0; wave < numWaves; wave++)
        {
            std::fill(bodyOwner.begin(), bodyOwner.end(), -1);

            for (size_t worker = 0; worker < workerCount; ++worker)
            {
                const int32_t workerId = static_cast<int32_t>(worker);
                const Pass& pass = passOffsets[wave * workerCount + worker];

                const auto claim = [&](ObjectDenseIndex body)
                    {
                        if (isStatic(body, staticRange))
                            return true;

                        const ObjectDenseIndex local = static_cast<ObjectDenseIndex>(body - claimRange.begin);
                        if (local >= claimRange.size())
                            return false;

                        int32_t& owner = bodyOwner[local];
                        if (owner != -1 && owner != workerId)
                            return false;

                        owner = workerId;
                        return true;
                    };

                for (size_t i = 0; i < pass.size; i++)
                {
                    const size_t idx = flatIndices[pass.begin + i];
                    if (idx >= collisions.size() || scheduled[idx] != 0)
                        return false;
                    scheduled[idx] = 1;

                    const ObjectPair& c = collisions[idx];
                    if (isStatic(c.a, staticRange) && isStatic(c.b, staticRange))
                        return false;

                    if (!claim(c.a) || !claim(c.b))
                        return false;
                }
            }
        }

        for (size_t i = 0; i < collisions.size(); ++i)
        {
            const ObjectPair& c = collisions[i];
            if (scheduled[i] == 0 && !(isStatic(c.a, staticRange) && isStatic(c.b, staticRange)))
                return false;
        }

        return true;
    }

    size_t SolvingPlan::getMemoryUsage() const
    {
        size_t total = 0;
        total += getVectorMemoryUsage(flatIndices);
        total += getVectorMemoryUsage(passOffsets);
        return total;
    }

    size_t SolvingPlanner::getMemoryUsage() const
    {
        size_t total = 0;
        total += getVectorMemoryUsage(pending);
        total += getVectorMemoryUsage(halfClaimed);
        total += getVectorMemoryUsage(nextPending);
        total += getVectorMemoryUsage(claimOwner);

        total += getVectorMemoryUsage(workerQueues);
        for (const auto& queue : workerQueues)
            total += getVectorMemoryUsage(queue);

        total += getVectorMemoryUsage(workerLoad);
        total += getVectorMemoryUsage(wavePool);
        total += getVectorMemoryUsage(simdRetry);
        total += getVectorMemoryUsage(groupPairs);

        total += getVectorMemoryUsage(adjacencyOffsets);
        total += getVectorMemoryUsage(adjacencyCursor);
        total += getVectorMemoryUsage(adjacencyTargets);
        total += getVectorMemoryUsage(bfsQueue);

        total += getVectorMemoryUsage(groupWorker);
        total += getVectorMemoryUsage(workerGroupCount);
        total += getVectorMemoryUsage(seeds);
        total += getVectorMemoryUsage(waveClaim);
        total += getVectorMemoryUsage(interiorPending);
        total += getVectorMemoryUsage(boundaryPending);

        return total;
    }
}