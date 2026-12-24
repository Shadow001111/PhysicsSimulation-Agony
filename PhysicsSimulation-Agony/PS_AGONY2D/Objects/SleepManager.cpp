#include "SleepManager.h"

#include "PS_AGONY2D/Profiling/TracyProfiler.h"

#include <algorithm>

namespace PS_AGONY2D
{
    namespace
    {
        // 'ascendingIndices' must be sorted ascending. Visits the body nearest the Dynamic/Sleeping boundary first,
        // because each adjacent move swaps with the boundary-side body of the source group.
        template<bool TO_SLEEP, class Func>
        void forEachNearestBoundaryFirst(std::span<const ObjectDenseIndex> ascendingIndices, Func&& func)
        {
            constexpr bool DESCENDING = TO_SLEEP == SLEEPING_AFTER_DYNAMIC;
            if constexpr (DESCENDING)
            {
                for (size_t i = ascendingIndices.size(); i-- > 0;) func(ascendingIndices[i]);
            }
            else
            {
                for (const ObjectDenseIndex index : ascendingIndices) func(index);
            }
        }
    }

    void SleepManager::sleepBody(ObjectDenseIndex bodyIndex, uint32_t sleepIslandId)
    {
        objectStorage.bodies.sleepIslandId[bodyIndex] = sleepIslandId;

        // preUpdate no longer refreshes render-old values for this body.
        objectStorage.bodies.renderOldCom[bodyIndex] = objectStorage.bodies.com[bodyIndex];
        objectStorage.bodies.renderOldRotation[bodyIndex] = objectStorage.bodies.rotation[bodyIndex];
        objectStorage.bodies.renderRotationWrapCount[bodyIndex] = Real(0);

        bodyIndex = objectStorage.moveBodyToGroup(bodyIndex, BodyGroup::Sleeping);

        objectStorage.moveBodyColliders(bodyIndex, BodyGroup::Sleeping);

        constraintStorage.moveBodyConstraints(objectStorage.bodies, bodyIndex, ConstraintGroup::Sleeping);

        sleepIslands.addMember(sleepIslandId, objectStorage.bodies.handleAtUnchecked(bodyIndex));
        sleptSincePass = true;
    }

    ObjectDenseIndex SleepManager::wakeOne(ObjectDenseIndex bodyIndex)
    {
        if (!objectStorage.bodies.inGroup(bodyIndex, BodyGroup::Sleeping)) [[unlikely]] return bodyIndex;

        objectStorage.bodies.sleepingTimer[bodyIndex] = 0.0f;

        bodyIndex = objectStorage.moveBodyToGroup(bodyIndex, BodyGroup::Dynamic);

        objectStorage.moveBodyColliders(bodyIndex, BodyGroup::Dynamic);

        constraintStorage.moveBodyConstraints(objectStorage.bodies, bodyIndex, ConstraintGroup::Active);

        return bodyIndex;
    }

    ObjectDenseIndex SleepManager::wakeBody(ObjectDenseIndex bodyIndex)
    {
        if (!objectStorage.bodies.inGroup(bodyIndex, BodyGroup::Sleeping)) [[unlikely]] return bodyIndex;

        // Other members move too, so track this body by handle.
        const uint32_t islandId = objectStorage.bodies.sleepIslandId[bodyIndex];
        const Handle handle = objectStorage.bodies.handleAtUnchecked(bodyIndex);
        wakeSleepIslands(std::span<const uint32_t>(&islandId, 1));
        return objectStorage.bodies.indexOfUnchecked(handle);
    }

    void SleepManager::wakeSleepIslands(std::span<const uint32_t> ids)
    {
        if (ids.empty() || objectStorage.bodies.range(BodyGroup::Sleeping).empty()) return;

        wakeScratch.clear();
        for (const uint32_t id : ids)
        {
            const std::span<const Handle> members = sleepIslands.findMembers(id);
            if (members.empty())
            {
                continue; // Unknown or duplicate id.
            }

            for (const Handle handle : members)
            {
                wakeScratch.push_back(objectStorage.bodies.indexOfUnchecked(handle));
            }
            sleepIslands.release(id);
        }

        // Indices are resolved once and ordered, so each move swaps only with the boundary-side body.
        std::sort(wakeScratch.begin(), wakeScratch.end());
        forEachNearestBoundaryFirst<false>(wakeScratch, [this](ObjectDenseIndex index) { wakeOne(index); });
    }

    void SleepManager::wakeAllBodies()
    {
        if (objectStorage.bodies.range(BodyGroup::Sleeping).empty()) return;

        wakeIdScratch.clear();
        sleepIslands.appendLiveIds(wakeIdScratch);
        wakeSleepIslands(wakeIdScratch);
    }

    void SleepManager::wakeCollectedIslandIds()
    {
        if (wakeIdScratch.empty()) return;
        wakeSleepIslands(wakeIdScratch);
    }

    void SleepManager::updateSleeping(
        ScratchPool& scratchPool,
        float deltaTime, Real speedThreshold, float sleepTimeThreshold,
        uint32_t islandCount, const Interactivity::BodyHolder& holder
    )
    {
        TRACY_SCOPE_N("Update sleeping");

        auto result = SleepDetector::findSleepyBodies(
            scratchPool, objectStorage.bodies, deltaTime, speedThreshold, sleepTimeThreshold, islandCount, holder, sleepIslands
        );

        if (result.sleepyBodies.data() == nullptr || result.sleepyBodies.empty()) return;

        forEachNearestBoundaryFirst<true>(result.sleepyBodies, [this, &result](ObjectDenseIndex index)
            {
                sleepBody(index, result.getSleepIslandId(objectStorage.bodies.islandId[index]));
            });
    }

    std::span<const uint32_t> SleepManager::takeWokenIslandIds()
    {
        return sleepIslands.takeWokenIds();
    }

    bool SleepManager::hasWokenIslands() const noexcept
    {
        return sleepIslands.hasWokenIds();
    }

    bool SleepManager::consumeSleptFlag() noexcept
    {
        const bool slept = sleptSincePass;
        sleptSincePass = false;
        return slept;
    }

    void SleepManager::collectSleepMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const noexcept
    {
        const uint32_t root = memoryTracking.createNode("SleepManager", 0, parentNodeIndex);

        memoryTracking.createNode("Wake scratch", getVectorMemoryUsage(wakeScratch), root);
        memoryTracking.createNode("Wake id scratch", getVectorMemoryUsage(wakeIdScratch), root);
        memoryTracking.createNode("Sleep islands", sleepIslands.getMemoryUsage(), root);
    }
}