#include "NarrowPhaseCollisionDetector.h"
#include "HelperMethods.h"
#include "Constants.h"

#include "PS_AGONY2D/Threading.h"

#include "PS_AGONY2D/Profiling/TracyProfiler.h"
#include "Ecstasy/Core/Portablity.h"

#include <tuple>
#include <algorithm>
#include <xmmintrin.h>

/*
 * NARROW PHASE: DESIGN NOTES
 *
 * Pipeline
 *   processPairs partitions pairs by (typeA <= typeB) into per-type vectors (same type: smaller collider index
 *   first), then dispatches one collision method per non-empty group via 'collisionFuncs'. Every method
 *   therefore sees one shape-type combination: no per-pair type branching. Methods only append to
 *   'outCollisionData'; warm-start data is attached afterwards by contact id.
 *
 * Conventions (all methods)
 *   - Normal points from A to B. Depth > 0 means penetration. Contact points lie on the surface of the shape
 *     that is the "reference" for the contact (circle/capsule surface, or the clipped incident edge).
 *   - Max 2 contacts. Ids must be stable between frames (warm starting):
 *       polygon/box face = REFERENCE_BODY_TAG | (faceIndex << 1) | clippedEndpoint, vertex contact = vertex tag | index,
 *       circle-box = BOX_FACE_* region flags, capsule-capsule = overlap end (0/1) or 2 for the closest point.
 *   - Rotation is stored as (cos, sin): right = (cos, sin), up = (-sin, cos). No trig at runtime.
 *   - Epsilons: ZERO_DIVISION_BOUNDARY(_SQUARED) guards divisions and degenerate features, SAT_EPSILON biases
 *     towards faces so the feature (and its id) does not flicker between frames.
 *   - Compiled with /fp:fast: NaN is not handled. Use std::fmin/std::fmax for clamps (not std::min/max or
 *     ternaries). Never rely on NaN comparisons.
 *   - Polygons are validated at build time (>= 3 vertices, no degenerate edges, unit normals cached in
 *     PolygonGeometry). Narrow phase does not re-check; do not add per-pair guards.
 *
 * Method style
 *   - One flat loop per method. Raw ECSTASY_RESTRICT pointers into the SoA arrays, hoisted out of the loop.
 *     No virtual calls, no helper calls in hot paths: small helpers are __forceinline, one-off logic is a lambda
 *     or a single template function. Early-out as soon as one separating test fails (cheapest tests first).
 *   - Work in the local space of the cheaper side: rotate the small shape (box, circle, capsule core: O(1)) into
 *     the polygon's frame instead of transforming all polygon vertices. Output is rotated back to world space.
 *   - Use reciprocal multiply (v * (1 / len)) instead of vector / scalar. Use squared distances until a root is needed.
 *   - Do not add more per-shape cached data (memory is already heavy with cached normals).
 *
 * How to add or change a method
 *   1. Keep the conventions above (normal A->B, stable ids, max 2 contacts).
 *   2. Pick the frame that avoids O(N) transforms. Prefer analytic projections for boxes and capsules.
 *   3. Reject early with bounding circles or the first separating axis. Avoid sqrt and division before the reject.
 *   4. Pure-math methods with a rare branch: use the SIMD batch pattern of circle-circle. Branch-heavy ones
 *      (clipping, feature selection) stay scalar.
 *   5. Register in 'collisionFuncs'. Argument order is (lower BodyType, higher BodyType).
 */

namespace PS_AGONY2D
{
    const SymmetricMatrix<NarrowPhaseCollisionDetector::CollisionFunc, NarrowPhaseCollisionDetector::BODY_TYPE_COUNT>
        NarrowPhaseCollisionDetector::collisionFuncs = [] {
        SymmetricMatrix<CollisionFunc, BODY_TYPE_COUNT> mat;

        auto add = [&](ColliderShapeType typeA, ColliderShapeType typeB, CollisionFunc func)
            {
                mat((size_t)typeA, (size_t)typeB) = func;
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
        return mat;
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

    std::span<BodyCollisionData> NarrowPhaseCollisionDetector::findCollisions(
        std::span<const ObjectPair> colliderPairs,
        ExecutionPolicy executionPolicy
    )
    {
        TRACY_SCOPE_N("Narrow phase");

        currentCollisionArray.clear();

        if (colliderPairs.empty())
        {
            previousCollisionArray.clear();
            contactCacheDirty = true;
            return {};
        }

        // Sleep/wake changed 'previousCollisionArray' after the cache was built.
        if (contactCacheDirty) rebuildContactCache();

        currentCollisionArray.reserve(colliderPairs.size());

        // Determine to use threading or not.
        bool useThreading = false;
        if (executionPolicy == ExecutionPolicy::ForceMultiThreaded)
        {
            useThreading = true;
        }
        else if (executionPolicy == ExecutionPolicy::ForceSingleThreaded)
        {
            useThreading = false;
        }
        else
        {
            useThreading = colliderPairs.size() > MULTITHREAD_PAIR_THRESHOLD;
        }

        // Find collisions.
        if (useThreading)
        {
            findCollisionsMultiThreaded(colliderPairs, colliderPairs.size() / PAIRS_PER_WORKER);
        }
        else
        {
            findCollisionsSingleThreaded(colliderPairs);
        }

        std::swap(currentCollisionArray, previousCollisionArray);
        currentCollisionArray.clear();

        return previousCollisionArray;
    }

    void NarrowPhaseCollisionDetector::rebuildContactCache()
    {
        TRACY_SCOPE_N("Rebuild contact cache");

        using Real4Simd = Ecstasy::Core::Simd<Real, sizeof(Real) * 32>;

        contactCacheDirty = false;

        const size_t prevCount = previousCollisionArray.size();
        contactCache.reset(prevCount);

        const BodyCollisionData* ECSTASY_RESTRICT prevPtr = previousCollisionArray.data();
        for (size_t i = 0; i < prevCount; i++)
        {
            const BodyCollisionData& prevData = prevPtr[i];

            // Zero accumulators are identical to a lookup miss: don't store them.
            const Real4Simd impulsesV = Real4Simd::loadu(reinterpret_cast<const Real*>(prevData.persistentContactData.data()));
            uint32_t impulseMask = (impulsesV != Real4Simd::fillLanesWithZero()).movemask();
            impulseMask &= (1u << (2u * prevData.contactCount)) - 1;
            const bool any = impulseMask != 0;
            if (!any) continue;

            contactCache.insert(makePairKey(prevData.colliderA, prevData.colliderB), uint32_t(i));
        }
    }

    void NarrowPhaseCollisionDetector::resetCollisionData()
    {
        previousCollisionArray.clear();
        contactCacheDirty = true; // The cache indexes the array that was just cleared.
    }

    void NarrowPhaseCollisionDetector::collectMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const
    {
        const uint32_t root = memoryTracking.createNode("Narrow phase", 0, parentNodeIndex);

        memoryTracking.createNode("Current collision array", getVectorMemoryUsage(currentCollisionArray), root);
        memoryTracking.createNode("Previous collision array", getVectorMemoryUsage(previousCollisionArray), root);

        size_t chunkBytes = getVectorMemoryUsage(chunks);
        for (const auto& chunkData : chunks)
        {
            for (const auto& vec : chunkData.pairs.getDirectAccess())
            {
                chunkBytes += getVectorMemoryUsage(vec);
            }
            chunkBytes += getVectorMemoryUsage(chunkData.results);
        }
        memoryTracking.createNode("Chunks", chunkBytes, root);

        size_t islandManifoldBytes = getVectorMemoryUsage(islandManifolds);
        for (const auto& stored : islandManifolds)
        {
            islandManifoldBytes += getVectorMemoryUsage(stored);
        }
        memoryTracking.createNode("Island manifolds", islandManifoldBytes, root);

        memoryTracking.createNode("Edited collider mask", getVectorMemoryUsage(editedColliderMask), root);

        memoryTracking.createNode("Contact cache", contactCache.memoryUsage(), root);

        memoryTracking.createNode("Wake cache", wakeCache.memoryUsage(), root);

        memoryTracking.createNode("Wake", getVectorMemoryUsage(wakeStaging) + getVectorMemoryUsage(wakeConsumed), root);
    }

    void NarrowPhaseCollisionDetector::findCollisionsSingleThreaded(std::span<const ObjectPair> colliderPairs)
    {
        if (chunks.empty()) chunks.resize(1);
        ChunkData& cd = chunks[0];

        // Same chunk partitioning as the multi-threaded path (when DETERMINISTIC), but results
        // are appended directly to 'allCollisionData': no intermediate buffer, no merge copy.
        const size_t total = colliderPairs.size();
        const size_t step = DETERMINISTIC ? DETERMINISTIC_CHUNK_SIZE : total;
        for (size_t start = 0; start < total; start += step)
        {
            cd.start = start;
            cd.end = std::min(start + step, total);
            cd.clear();
            processPairs(colliderPairs, cd, currentCollisionArray);
        }
    }

    void NarrowPhaseCollisionDetector::findCollisionsMultiThreaded(std::span<const ObjectPair> colliderPairs, size_t maxWorkerCount)
    {
        if (colliderPairs.empty()) [[unlikely]] return;

        auto& threadingBackend = Threading::getThreadingBackend();
        const size_t poolCount = threadingBackend.getThreadCount(); // Main thread not included.
        const size_t participants = std::max<size_t>(std::min<size_t>(maxWorkerCount, poolCount + 1), 1); // Includes main.

        if (participants <= 1)
        {
            findCollisionsSingleThreaded(colliderPairs);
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

        if (chunks.size() < chunkCount) chunks.resize(chunkCount);

        for (size_t i = 0; i < chunkCount; i++)
        {
            ChunkData& cd = chunks[i];
            cd.start = i * chunkSize;
            cd.end = std::min(cd.start + chunkSize, colliderPairs.size());
            cd.finished = false;
        }

        // Main takes chunks too, so never launch more workers than chunkCount - 1.
        const size_t launchCount = std::min<size_t>(participants - 1, chunkCount - 1);

        alignas(std::hardware_destructive_interference_size) std::atomic<uint32_t> workerChunkIndex{ 0 };
        alignas(std::hardware_destructive_interference_size) std::atomic<uint32_t> destroyedWorkerCount{ 0 };

        size_t nextToMerge = 0;
        auto mergeReady = [&](bool blocking)
            {
                while (nextToMerge < chunkCount)
                {
                    const ChunkData& cd = chunks[nextToMerge];
                    if (blocking) cd.finished.wait(false, std::memory_order_acquire);
                    else if (!cd.finished.load(std::memory_order_acquire)) return;

                    currentCollisionArray.insert(currentCollisionArray.end(), cd.results.begin(), cd.results.end());
                    nextToMerge++;
                }
            };

        auto workerFunc = [&](bool isMainThread)
            {
                while (true)
                {
                    const uint32_t chunkIndex = workerChunkIndex.fetch_add(1, std::memory_order_relaxed);
                    if (chunkIndex >= chunkCount) break;

                    ChunkData& cd = chunks[chunkIndex];
                    cd.clear();
                    processPairs(colliderPairs, cd, cd.results);

                    cd.finished.store(true, std::memory_order_release);
                    if (isMainThread)
                    {
                        mergeReady(false);
                    }
                    else
                    {
                        cd.finished.notify_one();
                    }
                }

                // Only pool workers signal; main never signals itself.
                if (!isMainThread)
                {
                    destroyedWorkerCount.fetch_add(1, std::memory_order_release);
                    destroyedWorkerCount.notify_one();
                }
            };

        if (launchCount > 0)
        {
            std::vector<uint32_t> threadIndices(launchCount);
            for (uint32_t i = 0; i < launchCount; i++)
            {
                threadIndices[i] = i;
            }

            threadingBackend.launch(
                launchCount,
                [](void* ctx, size_t) { (*static_cast<decltype(workerFunc)*>(ctx))(false); },
                &workerFunc,
                threadIndices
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
                if (value == launchCount) break;
                destroyedWorkerCount.wait(value, std::memory_order_acquire);
            }
        }
    }

    void NarrowPhaseCollisionDetector::processPairs(std::span<const ObjectPair> pairs, ChunkData& chunkData, CacheLineAlignedVector<BodyCollisionData>& out)
    {
        TRACY_SCOPE_N("Process pair range");

        const size_t firstResult = out.size();

        const ColliderShapeType* ECSTASY_RESTRICT shapeTypePtr = colliders.shapeType;

        // Partition the given range into type-specific vectors.
        {
            // TODO: Maybe do it with handle slots, not dense indices. If yes, then we need to rollback from optimization and return to branches.

            TRACY_SCOPE_N("Partition");
            auto pairsDA = chunkData.pairs.getDirectAccess();
            for (size_t i = chunkData.start; i < chunkData.end; i++)
            {
                auto [colliderIndexA, colliderIndexB] = pairs[i];

                // Cast to u64 for indexing into matrix and for bitwise operations.
                const uint64_t typeA = uint64_t(shapeTypePtr[colliderIndexA]);
                const uint64_t typeB = uint64_t(shapeTypePtr[colliderIndexB]);

                // Combine type and collider index into single number.
                // Type will occupy higher bits, so it will matter more for comparision.
                // Collider index will only matter if types are the same.
                const uint64_t compA = (typeA << 32) | colliderIndexA;
                const uint64_t compB = (typeB << 32) | colliderIndexB;

                // Canonizes.
                // If types are different, 'min' gets smaller type and collider index with it.
                // If types are same, 'min' gets smaller collider index.
                const uint64_t min = std::min(compA, compB);
                const uint64_t max = std::max(compA, compB);

                // Unpack data.
                const uint64_t typeMin = min >> 32;
                const uint64_t typeMax = max >> 32;

                // Cast to 32-bit throws higher bits away.
                const ObjectDenseIndex colliderIndexMin = min;
                const ObjectDenseIndex colliderIndexMax = max;

                pairsDA[chunkData.pairs.unsafeIndex(typeMax, typeMin)].emplace_back(colliderIndexMin, colliderIndexMax);
            }
        }

        // Dispatch each non-empty type group.
        const auto pairsDA = chunkData.pairs.getDirectAccess();
        const auto collisionFuncsDA = collisionFuncs.getDirectAccess();

        constexpr size_t count = chunkData.pairs.STORED_COUNT;
        for (size_t i = 0; i < count; i++)
        {
            auto& vec = pairsDA[i];
            if (!vec.empty())
            {
                CollisionFunc func = collisionFuncsDA[i];
                if (func) [[likely]]
                {
                    (this->*func)(vec, out);
                }
            }
        }

        finalizeResults(firstResult, out);
    }

    void NarrowPhaseCollisionDetector::finalizeResults(size_t firstResult, std::span<BodyCollisionData> results)
    {
        TRACY_SCOPE_N("Finalize results");

        const HandleTable& handles = *colliders.handles;
        BodyCollisionData* ECSTASY_RESTRICT resultPtr = results.data();
        const size_t end = results.size();

        // Overwrites the index view of the union with handles.
        auto toHandles = [&handles](BodyCollisionData& d)
            {
                const ObjectDenseIndex indexA = d.indexA;
                const ObjectDenseIndex indexB = d.indexB;
                d.colliderA = handles.handleAt(indexA);
                d.colliderB = handles.handleAt(indexB);
            };

        if (contactCache.empty())
        {
            for (size_t r = firstResult; r < end; r++) toHandles(resultPtr[r]);
            return;
        }

        const BodyCollisionData* ECSTASY_RESTRICT prevDataPtr = previousCollisionArray.data();

        // Pair keys computed LOOKAHEAD results ahead (right after their handle conversion) and kept in a ring,
        // so each key is computed once: it is used for the prefetch now and for the lookup later.
        constexpr size_t LOOKAHEAD = 8; // Power of two.
        constexpr size_t RING_MASK = LOOKAHEAD - 1;
        uint64_t keys[LOOKAHEAD];

        const size_t warmupEnd = std::min(firstResult + LOOKAHEAD, end);
        for (size_t r = firstResult; r < warmupEnd; r++)
        {
            BodyCollisionData& d = resultPtr[r];
            toHandles(d);
            const uint64_t key = makePairKey(d.colliderA, d.colliderB);
            keys[(r - firstResult) & RING_MASK] = key;
            contactCache.prefetch(key);
        }

        for (size_t r = firstResult; r < end; r++)
        {
            // Slot of 'r' equals the slot of 'r + LOOKAHEAD': read the key, then reuse the slot.
            const size_t slot = (r - firstResult) & RING_MASK;
            const uint64_t key = keys[slot];

            const size_t ahead = r + LOOKAHEAD;
            if (ahead < end)
            {
                BodyCollisionData& n = resultPtr[ahead];
                toHandles(n);
                const uint64_t nextKey = makePairKey(n.colliderA, n.colliderB);
                keys[slot] = nextKey;
                contactCache.prefetch(nextKey);
            }

            BodyCollisionData& currData = resultPtr[r];
            const uint32_t idx = contactCache.find(key);
            if (idx == ContactCache::NONE) continue;

            const BodyCollisionData& prevData = prevDataPtr[idx];
            if (prevData.colliderA != currData.colliderA || prevData.colliderB != currData.colliderB) continue;
            const uint32_t prevContactCount = prevData.contactCount;

            // Match current contacts with previous frame contacts using contactIds.
            for (uint32_t i = 0; i < currData.contactCount; i++)
            {
                const uint32_t id = currData.contactIds[i];
                if (id == prevData.contactIds[0])
                    currData.persistentContactData[i] = prevData.persistentContactData[0];
                else if (prevContactCount > 1 && id == prevData.contactIds[1])
                    currData.persistentContactData[i] = prevData.persistentContactData[1];
            }
        }
    }
}