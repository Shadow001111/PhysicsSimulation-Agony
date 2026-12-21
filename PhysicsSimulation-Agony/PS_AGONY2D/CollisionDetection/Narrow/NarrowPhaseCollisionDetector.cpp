#include "NarrowPhaseCollisionDetector.h"
#include "HelperMethods.h"
#include "Constants.h"

#include "PS_AGONY2D/Threading.h"

#include "PS_AGONY2D/Profiling/TracyProfiler.h"
#include "Ecstasy/Core/Portability.h"

#include <algorithm>
#include <array>
#include <tuple>
#include <xmmintrin.h>

namespace PS_AGONY2D
{
    const NarrowPhaseCollisionDetector::CollisionFuncMatrix NarrowPhaseCollisionDetector::collisionFuncs = []
        {
            CollisionFuncMatrix matrix;

            auto add = [&](ColliderShapeType typeA, ColliderShapeType typeB, CollisionFunc func)
                {
                    matrix(size_t(typeA), size_t(typeB)) = func;
                };

            add(ColliderShapeType::Circle, ColliderShapeType::Circle, &NarrowPhaseCollisionDetector::collisionCircleCircle);
            add(ColliderShapeType::Circle, ColliderShapeType::Box, &NarrowPhaseCollisionDetector::collisionCircleBox);
            add(ColliderShapeType::Circle, ColliderShapeType::Polygon, &NarrowPhaseCollisionDetector::collisionCirclePolygon);
            add(ColliderShapeType::Circle, ColliderShapeType::Capsule, &NarrowPhaseCollisionDetector::collisionCircleCapsule);

            add(ColliderShapeType::Box, ColliderShapeType::Box, &NarrowPhaseCollisionDetector::collisionBoxBox);
            add(ColliderShapeType::Box, ColliderShapeType::Polygon, &NarrowPhaseCollisionDetector::collisionBoxPolygon);
            add(ColliderShapeType::Box, ColliderShapeType::Capsule, &NarrowPhaseCollisionDetector::collisionBoxCapsule);

            add(ColliderShapeType::Polygon, ColliderShapeType::Polygon, &NarrowPhaseCollisionDetector::collisionPolygonPolygon);
            add(ColliderShapeType::Polygon, ColliderShapeType::Capsule, &NarrowPhaseCollisionDetector::collisionPolygonCapsule);

            add(ColliderShapeType::Capsule, ColliderShapeType::Capsule, &NarrowPhaseCollisionDetector::collisionCapsuleCapsule);
            return matrix;
        }();

    void NarrowPhaseCollisionDetector::setDataViewers(
        const BodySoAViewer& bodies,
        const ColliderSoAViewer& colliders,
        const CircleSoAViewer& circles,
        const BoxSoAViewer& boxes,
        const PolygonSoAViewer& polygons,
        const CapsuleSoAViewer& capsules
    )
    {
        this->bodies = bodies;
        this->colliders = colliders;
        this->circles = circles;
        this->boxes = boxes;
        this->polygons = polygons;
        this->capsules = capsules;
    }

    std::span<CollisionData> NarrowPhaseCollisionDetector::findCollisions(
        ScratchPool& scratchPool,
        std::span<const ObjectPair> colliderPairs,
        ExecutionPolicy executionPolicy
    )
    {
        TRACY_SCOPE_N("Narrow phase");

        if (colliderPairs.empty())
        {
            previousCollisionArray->clear();
            contactCacheDirty = true;
            return {};
        }

        // Sleep/wake changed 'previousCollisionArray' after the cache was built.
        if (contactCacheDirty)
        {
            rebuildContactCache();
        }

        DynamicScratch<CollisionData> currentCollisionArray =
            acquireDynamicScratch<CollisionData>(scratchPool, colliderPairs.size());

        // Determine to use threading or not.
        bool useThreading = false;
        if (executionPolicy == ExecutionPolicy::ForceMultiThreaded)
        {
            useThreading = true;
        }
        else if (executionPolicy != ExecutionPolicy::ForceSingleThreaded)
        {
            useThreading = colliderPairs.size() > MULTITHREAD_PAIR_THRESHOLD;
        }

        // Find collisions.
        if (useThreading)
        {
            findCollisionsMultiThreaded(
                scratchPool, colliderPairs, colliderPairs.size() / PAIRS_PER_WORKER, currentCollisionArray);
        }
        else
        {
            findCollisionsSingleThreaded(scratchPool, colliderPairs, currentCollisionArray);
        }

        currentCollisionArray.swapContents(*previousCollisionArray);
        scratchPool.giveBack(currentCollisionArray.buffer());

        return *previousCollisionArray;
    }

    void NarrowPhaseCollisionDetector::rebuildContactCache()
    {
        TRACY_SCOPE_N("Rebuild contact cache");

        contactCacheDirty = false;

        const size_t previousCount = previousCollisionArray->size();
        contactCache.reset(previousCount);

        const CollisionData* ECSTASY_RESTRICT previousPtr = previousCollisionArray->data();
        for (size_t i = 0; i < previousCount; i++)
        {
            const CollisionData& previous = previousPtr[i];

            // Zero accumulators are identical to a lookup miss: don't store them.
            const RealV4 impulses = Simd::loadu<RealV4::ValueType, RealV4::bits>(
                reinterpret_cast<const Real*>(previous.persistentContactData.data()));
            uint32_t impulseMask = Simd::movemask(impulses != Simd::fillLanesWithZero<RealV4::ValueType, RealV4::bits>());
            impulseMask &= (1u << (2u * previous.contactCount)) - 1;
            if (impulseMask == 0)
            {
                continue;
            }

            contactCache.insert(makePairKey(previous.colliderA, previous.colliderB), uint32_t(i));
        }
    }

    void NarrowPhaseCollisionDetector::resetCollisionData()
    {
        previousCollisionArray->clear();
        contactCacheDirty = true; // The cache indexes the array that was just cleared.
    }

    void NarrowPhaseCollisionDetector::collectMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const
    {
        const uint32_t root = memoryTracking.createNode("Narrow phase", 0, parentNodeIndex);

        memoryTracking.createNode("Collision array", previousCollisionArray->capacityBytes(), root);

        // Pool scratch buffers are not counted here.
        memoryTracking.createNode("Chunks", getVectorMemoryUsage(chunks), root);

        size_t islandManifoldBytes = getVectorMemoryUsage(islandManifolds);
        for (const auto& stored : islandManifolds)
        {
            islandManifoldBytes += getVectorMemoryUsage(stored);
        }
        memoryTracking.createNode("Island manifolds", islandManifoldBytes, root);

        memoryTracking.createNode("Contact cache", contactCache.memoryUsage(), root);
    }

    void NarrowPhaseCollisionDetector::findCollisionsSingleThreaded(
        ScratchPool& scratchPool,
        std::span<const ObjectPair> colliderPairs,
        DynamicScratch<CollisionData>& outCollisionData
    )
    {
        // Same chunk partitioning as the multi-threaded path (when DETERMINISTIC), but results
        // are appended directly to 'outCollisionData': no intermediate buffer, no merge copy.
        const size_t total = colliderPairs.size();
        const size_t step = DETERMINISTIC ? DETERMINISTIC_CHUNK_SIZE : total;
        const size_t chunkCapacity = std::min(step, total);

        TypedScratch<ObjectPair> pairStorage = scratchPool.acquire<ObjectPair>(2 * chunkCapacity);
        TypedScratch<uint8_t> groupStorage = scratchPool.acquire<uint8_t>(chunkCapacity);
        const PartitionScratch partition{ pairStorage.data(), pairStorage.data() + chunkCapacity, groupStorage.data() };

        for (size_t begin = 0; begin < total; begin += step)
        {
            const size_t count = std::min(step, total - begin);
            processPairs(colliderPairs.subspan(begin, count), partition, outCollisionData);
        }

        scratchPool.giveBack(groupStorage);
        scratchPool.giveBack(pairStorage);
    }

    void NarrowPhaseCollisionDetector::findCollisionsMultiThreaded(
        ScratchPool& scratchPool,
        std::span<const ObjectPair> colliderPairs,
        size_t maxWorkerCount,
        DynamicScratch<CollisionData>& outCollisionData
    )
    {
        if (colliderPairs.empty()) [[unlikely]]
        {
            return;
        }

        auto& threadingBackend = Threading::getThreadingBackend();
        const size_t poolCount = threadingBackend.getThreadCount(); // Main thread not included.
        const size_t participants = std::max<size_t>(std::min<size_t>(maxWorkerCount, poolCount + 1), 1); // Includes main.

        if (participants <= 1)
        {
            findCollisionsSingleThreaded(scratchPool, colliderPairs, outCollisionData);
            return;
        }

        size_t chunkCount, chunkSize;
        if constexpr (DETERMINISTIC)
        {
            chunkSize = DETERMINISTIC_CHUNK_SIZE;
            chunkCount = (colliderPairs.size() + chunkSize - 1) / chunkSize;
        }
        else
        {
            std::tie(chunkCount, chunkSize) = Threading::getChunkCountAndSize(
                participants, colliderPairs.size(), LOAD_BALANCING_FACTOR);
        }

        if (chunks.size() < chunkCount)
        {
            chunks.resize(chunkCount);
        }

        // The pool is not thread safe: everything is acquired before launching.
        for (size_t i = 0; i < chunkCount; i++)
        {
            ChunkData& chunk = chunks[i];
            const size_t pairCount = std::min(chunkSize, colliderPairs.size() - i * chunkSize);
            chunk.results = acquireDynamicScratch<CollisionData>(scratchPool, pairCount);
            chunk.finished = false;
        }

        // Main takes chunks too, so never launch more workers than chunkCount - 1.
        const size_t launchCount = std::min<size_t>(participants - 1, chunkCount - 1);
        const size_t partitionCount = launchCount + 1;

        TypedScratch<ObjectPair> pairStorage = scratchPool.acquire<ObjectPair>(2 * chunkSize * partitionCount);
        TypedScratch<uint8_t> groupStorage = scratchPool.acquire<uint8_t>(chunkSize * partitionCount);
        ObjectPair* const pairPtr = pairStorage.data();
        uint8_t* const groupPtr = groupStorage.data();

        alignas(std::hardware_destructive_interference_size) std::atomic<uint32_t> workerChunkIndex{ 0 };
        alignas(std::hardware_destructive_interference_size) std::atomic<uint32_t> destroyedWorkerCount{ 0 };
        std::atomic<uint32_t> nextPartitionIndex{ 0 };

        size_t nextToMerge = 0;
        auto mergeReady = [&](bool blocking)
            {
                while (nextToMerge < chunkCount)
                {
                    const ChunkData& chunk = chunks[nextToMerge];
                    if (blocking)
                    {
                        chunk.finished.wait(false, std::memory_order_acquire);
                    }
                    else if (!chunk.finished.load(std::memory_order_acquire))
                    {
                        return;
                    }

                    outCollisionData.insert(outCollisionData.end(), chunk.results.begin(), chunk.results.end());
                    nextToMerge++;
                }
            };

        auto workerFunc = [&](bool isMainThread)
            {
                const size_t partitionIndex = nextPartitionIndex.fetch_add(1, std::memory_order_relaxed);
                ObjectPair* const canonicalPairs = pairPtr + 2 * chunkSize * partitionIndex;
                const PartitionScratch partition{
                    canonicalPairs, canonicalPairs + chunkSize, groupPtr + chunkSize * partitionIndex };

                while (true)
                {
                    const uint32_t chunkIndex = workerChunkIndex.fetch_add(1, std::memory_order_relaxed);
                    if (chunkIndex >= chunkCount)
                    {
                        break;
                    }

                    ChunkData& chunk = chunks[chunkIndex];
                    const size_t begin = chunkIndex * chunkSize;
                    const size_t count = std::min(chunkSize, colliderPairs.size() - begin);
                    processPairs(colliderPairs.subspan(begin, count), partition, chunk.results);

                    chunk.finished.store(true, std::memory_order_release);
                    if (isMainThread)
                    {
                        mergeReady(false);
                    }
                    else
                    {
                        chunk.finished.notify_one();
                    }
                }

                // Only pool workers signal; main never signals itself.
                if (!isMainThread)
                {
                    destroyedWorkerCount.fetch_add(1, std::memory_order_release);
                    destroyedWorkerCount.notify_one();
                }
            };

        TypedScratch<uint32_t> threadIndices;
        if (launchCount > 0)
        {
            threadIndices = scratchPool.acquire<uint32_t>(launchCount);
            uint32_t* const threadIndexPtr = threadIndices.data();
            for (uint32_t i = 0; i < launchCount; i++)
            {
                threadIndexPtr[i] = i;
            }

            threadingBackend.launch(
                launchCount,
                [](void* context, size_t)
                {
                    (*static_cast<decltype(workerFunc)*>(context))(false);
                },
                &workerFunc,
                std::span<uint32_t>(threadIndexPtr, launchCount)
            );
        }

        workerFunc(true);
        {
            TRACY_SCOPE_N("Wait for workers to finish and combine data");
            mergeReady(true);
        }
        if (launchCount > 0)
        {
            TRACY_SCOPE_N("Wait for workers to get destroyed");
            while (true)
            {
                const auto value = destroyedWorkerCount.load(std::memory_order_acquire);
                if (value == launchCount)
                {
                    break;
                }
                destroyedWorkerCount.wait(value, std::memory_order_acquire);
            }
        }

        scratchPool.giveBack(threadIndices);
        scratchPool.giveBack(groupStorage);
        scratchPool.giveBack(pairStorage);
        for (size_t i = 0; i < chunkCount; i++)
        {
            scratchPool.giveBack(chunks[i].results.buffer());
            chunks[i].results = {};
        }
    }

    void NarrowPhaseCollisionDetector::processPairs(
        std::span<const ObjectPair> pairs,
        const PartitionScratch& partition,
        DynamicScratch<CollisionData>& outCollisionData
    )
    {
        TRACY_SCOPE_N("Process pair range");

        constexpr size_t GROUP_COUNT = CollisionFuncMatrix::STORED_COUNT;

        const size_t firstResult = outCollisionData.size();
        const size_t pairCount = pairs.size();

        const ColliderShapeType* ECSTASY_RESTRICT shapeTypePtr = colliders.shapeType;
        ObjectPair* ECSTASY_RESTRICT canonicalPairs = partition.canonicalPairs;
        ObjectPair* ECSTASY_RESTRICT groupedPairs = partition.groupedPairs;
        uint8_t* ECSTASY_RESTRICT groupIndices = partition.groupIndices;

        std::array<uint32_t, GROUP_COUNT> groupOffsets{};

        // Group the pairs by shape types (stable counting sort).
        {
            TRACY_SCOPE_N("Partition");

            for (size_t i = 0; i < pairCount; i++)
            {
                auto [colliderIndexA, colliderIndexB] = pairs[i];

                // Cast to u64 for indexing into matrix and for bitwise operations.
                const uint64_t typeA = uint64_t(shapeTypePtr[colliderIndexA]);
                const uint64_t typeB = uint64_t(shapeTypePtr[colliderIndexB]);

                // Combine type and collider index into single number.
                // Type will occupy higher bits, so it will matter more for comparison.
                // Collider index will only matter if types are the same.
                const uint64_t combinedA = (typeA << 32) | colliderIndexA;
                const uint64_t combinedB = (typeB << 32) | colliderIndexB;

                // Canonizes.
                // If types are different, 'lower' gets smaller type and collider index with it.
                // If types are same, 'lower' gets smaller collider index.
                const uint64_t lower = std::min(combinedA, combinedB);
                const uint64_t upper = std::max(combinedA, combinedB);

                const size_t groupIndex = collisionFuncs.unsafeIndex(upper >> 32, lower >> 32);

                // Cast to 32-bit throws higher bits away.
                canonicalPairs[i] = { ObjectDenseIndex(lower), ObjectDenseIndex(upper) };
                groupIndices[i] = uint8_t(groupIndex);
                groupOffsets[groupIndex]++;
            }

            uint32_t offset = 0;
            for (uint32_t& groupOffset : groupOffsets)
            {
                const uint32_t groupSize = groupOffset;
                groupOffset = offset;
                offset += groupSize;
            }

            for (size_t i = 0; i < pairCount; i++)
            {
                groupedPairs[groupOffsets[groupIndices[i]]++] = canonicalPairs[i];
            }
        }

        // Dispatch each non-empty type group. Offsets now mark the group ends.
        const auto collisionFuncsDirect = collisionFuncs.getDirectAccess();

        uint32_t groupBegin = 0;
        for (size_t i = 0; i < GROUP_COUNT; i++)
        {
            const uint32_t groupEnd = groupOffsets[i];
            if (groupEnd != groupBegin)
            {
                const CollisionFunc func = collisionFuncsDirect[i];
                if (func) [[likely]]
                {
                    (this->*func)({ groupedPairs + groupBegin, groupEnd - groupBegin }, outCollisionData);
                }
            }
            groupBegin = groupEnd;
        }

        finalizeResults(firstResult, outCollisionData);
    }

    void NarrowPhaseCollisionDetector::finalizeResults(size_t firstResult, std::span<CollisionData> results)
    {
        TRACY_SCOPE_N("Finalize results");

        const HandleTable& handles = *colliders.handles;
        CollisionData* ECSTASY_RESTRICT resultPtr = results.data();
        const size_t end = results.size();

        // Overwrites the index view of the union with handles.
        auto toHandles = [&handles](CollisionData& collision)
            {
                const ObjectDenseIndex indexA = collision.indexA;
                const ObjectDenseIndex indexB = collision.indexB;
                collision.colliderA = handles.handleAtUnchecked(indexA);
                collision.colliderB = handles.handleAtUnchecked(indexB);
            };

        if (contactCache.empty())
        {
            for (size_t i = firstResult; i < end; i++)
            {
                toHandles(resultPtr[i]);
            }
            return;
        }

        const CollisionData* ECSTASY_RESTRICT previousPtr = previousCollisionArray->data();

        // Pair keys computed LOOKAHEAD results ahead (right after their handle conversion) and kept in a ring,
        // so each key is computed once: it is used for the prefetch now and for the lookup later.
        constexpr size_t LOOKAHEAD = 8; // Power of two.
        constexpr size_t RING_MASK = LOOKAHEAD - 1;
        uint64_t keys[LOOKAHEAD];

        const size_t warmupEnd = std::min(firstResult + LOOKAHEAD, end);
        for (size_t i = firstResult; i < warmupEnd; i++)
        {
            CollisionData& collision = resultPtr[i];
            toHandles(collision);
            const uint64_t key = makePairKey(collision.colliderA, collision.colliderB);
            keys[(i - firstResult) & RING_MASK] = key;
            contactCache.prefetch(key);
        }

        for (size_t i = firstResult; i < end; i++)
        {
            // Slot of 'i' equals the slot of 'i + LOOKAHEAD': read the key, then reuse the slot.
            const size_t ringSlot = (i - firstResult) & RING_MASK;
            const uint64_t key = keys[ringSlot];

            const size_t ahead = i + LOOKAHEAD;
            if (ahead < end)
            {
                CollisionData& next = resultPtr[ahead];
                toHandles(next);
                const uint64_t nextKey = makePairKey(next.colliderA, next.colliderB);
                keys[ringSlot] = nextKey;
                contactCache.prefetch(nextKey);
            }

            CollisionData& current = resultPtr[i];
            const uint32_t previousIndex = contactCache.find(key);
            if (previousIndex == ContactCache::NONE)
            {
                continue;
            }

            const CollisionData& previous = previousPtr[previousIndex];
            if (previous.colliderA != current.colliderA || previous.colliderB != current.colliderB)
            {
                continue;
            }
            const uint32_t previousContactCount = previous.contactCount;

            // Match current contacts with previous frame contacts using contactIds.
            for (uint32_t contact = 0; contact < current.contactCount; contact++)
            {
                const uint32_t contactId = current.contactIds[contact];
                if (contactId == previous.contactIds[0])
                {
                    current.persistentContactData[contact] = previous.persistentContactData[0];
                }
                else if (previousContactCount > 1 && contactId == previous.contactIds[1])
                {
                    current.persistentContactData[contact] = previous.persistentContactData[1];
                }
            }
        }
    }
}