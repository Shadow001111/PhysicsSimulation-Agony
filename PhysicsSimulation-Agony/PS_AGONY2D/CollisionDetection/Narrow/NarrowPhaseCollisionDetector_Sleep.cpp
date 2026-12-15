#include "NarrowPhaseCollisionDetector.h"
#include "Constants.h"

#include "PS_AGONY2D/Profiling/TracyProfiler.h"
#include "Ecstasy/Core/Portability.h"

#include <algorithm>

namespace PS_AGONY2D
{
    void NarrowPhaseCollisionDetector::sleepContactData(IndexRange sleepingBodies)
    {
        TRACY_SCOPE_N("Sleep contact data");

        if (sleepingBodies.empty() || previousCollisionArray.empty()) return;

        const HandleTable& handles = *colliders.handles;
        const ObjectDenseIndex* ECSTASY_RESTRICT colliderBody = colliders.bodyIndex;
        const ObjectDenseIndex* ECSTASY_RESTRICT sleepIslandIdPtr = bodies.sleepIslandId;
        const uint32_t sleepBegin = static_cast<uint32_t>(sleepingBodies.begin);
        const uint32_t sleepSize = static_cast<uint32_t>(sleepingBodies.size());

        // Single stable compaction pass: preserves order. Manifolds of deleted colliders are dropped.
        BodyCollisionData* ECSTASY_RESTRICT data = previousCollisionArray.data();
        const size_t count = previousCollisionArray.size();
        size_t write = 0;
        for (size_t r = 0; r < count; r++)
        {
            const BodyCollisionData& d = data[r];

            const uint32_t indexA = handles.indexOf(d.colliderA);
            const uint32_t indexB = handles.indexOf(d.colliderB);
            if ((indexA == Handle::NULL_DENSE_INDEX) || (indexB == Handle::NULL_DENSE_INDEX)) continue;

            // Unsigned wrap rejects bodies below the range as well.
            const uint32_t bodyA = colliderBody[indexA];
            const uint32_t bodyB = colliderBody[indexB];
            uint32_t id = 0;
            if (bodyA - sleepBegin < sleepSize) id = sleepIslandIdPtr[bodyA];
            else if (bodyB - sleepBegin < sleepSize) id = sleepIslandIdPtr[bodyB];

            if (id != 0)
            {
                const size_t slot = size_t(id) - FIRST_SLEEP_ISLAND_ID;
                if (slot >= islandManifolds.size()) [[unlikely]] islandManifolds.resize(slot + 1);
                islandManifolds[slot].push_back(d);
                continue;
            }
            if (write != r) data[write] = d;
            write++;
        }

        if (write != count)
        {
            previousCollisionArray.resize(write);
            contactCacheDirty = true;
        }
    }

    void NarrowPhaseCollisionDetector::wakeContactData(std::span<const uint32_t> islandIds)
    {
        TRACY_SCOPE_N("Wake contact data");

        // Stage the woken islands' manifolds (in the given island order: deterministic). Deleted colliders are dropped.
        wakeStaging.clear();
        for (const uint32_t id : islandIds)
        {
            const size_t slot = size_t(id) - FIRST_SLEEP_ISLAND_ID; // id < FIRST wraps and fails the bound check.
            if (slot >= islandManifolds.size()) [[unlikely]] continue;

            std::vector<BodyCollisionData>& stored = islandManifolds[slot];
            for (const BodyCollisionData& s : stored)
            {
                if (isAlive(s)) wakeStaging.push_back(s);
            }
            stored.clear();
        }

        const size_t stagedCount = wakeStaging.size();
        if (stagedCount == 0) return;

        // Small table over the staged pair keys. Duplicate pairs: the first one wins, the rest are dropped.
        wakeConsumed.assign(stagedCount, uint8_t(0));
        wakeCache.reset(stagedCount);
        for (size_t i = 0; i < stagedCount; i++)
        {
            const uint64_t key = makePairKey(wakeStaging[i].colliderA, wakeStaging[i].colliderB);
            if (wakeCache.find(key) == ContactCache::NONE) wakeCache.insert(key, uint32_t(i));
            else wakeConsumed[i] = 1;
        }

        // One read-only pass over this frame's manifolds: pairs generated this frame keep their fresh geometry and
        // take the stored impulses. A flipped collider order means different normal and ids: nothing to take.
        BodyCollisionData* ECSTASY_RESTRICT cur = previousCollisionArray.data();
        const size_t currentCount = previousCollisionArray.size();
        for (size_t i = 0; i < currentCount; i++)
        {
            BodyCollisionData& c = cur[i];
            const uint32_t idx = wakeCache.find(makePairKey(c.colliderA, c.colliderB));
            if (idx == ContactCache::NONE) continue;

            wakeConsumed[idx] = 1;
            const BodyCollisionData& s = wakeStaging[idx];
            if (c.colliderA != s.colliderA || c.colliderB != s.colliderB) continue;

            for (uint32_t a = 0; a < c.contactCount; a++)
            {
                for (uint32_t b = 0; b < s.contactCount; b++)
                {
                    if (c.contactIds[a] == s.contactIds[b])
                    {
                        c.persistentContactData[a] = s.persistentContactData[b];
                        break;
                    }
                }
            }
        }

        // Not generated this frame (partner static, or broad phase skipped the pair): restore the whole manifold.
        for (size_t i = 0; i < stagedCount; i++)
        {
            if (wakeConsumed[i]) continue;
            previousCollisionArray.push_back(wakeStaging[i]);
            contactCacheDirty = true;
        }
    }

    void NarrowPhaseCollisionDetector::takeContactsOfColliders(
        std::span<const Handle> colliderHandles,
        std::vector<uint32_t>& outSleepIslandIds,
        std::vector<Handle>& outAwakePartners)
    {
        if (colliderHandles.empty()) return;

        size_t maxSlot = 0;
        for (const Handle h : colliderHandles) maxSlot = std::max(maxSlot, size_t(h.slot));
        if (editedColliderMask.size() <= maxSlot) editedColliderMask.resize(maxSlot + 1, uint8_t(0));

        uint8_t* const mask = editedColliderMask.data();
        const size_t maskSize = editedColliderMask.size();
        for (const Handle h : colliderHandles) mask[h.slot] = 1;

        const auto edited = [mask, maskSize](Handle h) noexcept { return size_t(h.slot) < maskSize && mask[h.slot] != 0; };

        for (size_t slot = 0; slot < islandManifolds.size(); slot++)
        {
            std::vector<BodyCollisionData>& stored = islandManifolds[slot];
            size_t write = 0;
            const size_t count = stored.size();
            for (size_t r = 0; r < count; r++)
            {
                if (edited(stored[r].colliderA) || edited(stored[r].colliderB)) continue;
                if (write != r) stored[write] = stored[r];
                write++;
            }
            if (write == count) continue;

            stored.erase(stored.begin() + write, stored.end());
            outSleepIslandIds.push_back(static_cast<uint32_t>(slot + FIRST_SLEEP_ISLAND_ID));
        }

        for (const BodyCollisionData& d : previousCollisionArray)
        {
            const bool editedA = edited(d.colliderA);
            const bool editedB = edited(d.colliderB);
            if (editedA == editedB) continue;
            outAwakePartners.push_back(editedA ? d.colliderB : d.colliderA);
        }

        for (const Handle h : colliderHandles) mask[h.slot] = 0;
    }
}
