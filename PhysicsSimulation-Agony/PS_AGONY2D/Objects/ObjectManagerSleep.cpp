#include "ObjectManager.h"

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

    template<BodyGroup FROM, BodyGroup TO>
    ObjectDenseIndex ObjectManager::moveBodyToAdjacentGroup(ObjectDenseIndex bodyIndex)
    {
        constexpr size_t FROM_INDEX = size_t(FROM);
        constexpr size_t TO_INDEX = size_t(TO);
        static_assert(FROM_INDEX + 1 == TO_INDEX || TO_INDEX + 1 == FROM_INDEX);

        uint32_t* const starts = bodies.groupStarts;
        ObjectDenseIndex target;
        if constexpr (FROM_INDEX < TO_INDEX)
        {
            target = starts[TO_INDEX] - 1;
            starts[TO_INDEX]--;
        }
        else
        {
            target = starts[FROM_INDEX];
            starts[FROM_INDEX]++;
        }

        swapBodies(bodyIndex, target);
        bodies.groupCounts[FROM_INDEX]--;
        bodies.groupCounts[TO_INDEX]++;
        return target;
    }

    ObjectDenseIndex ObjectManager::sleepBody(ObjectDenseIndex bodyIndex, uint32_t sleepIslandId)
    {
        bodies.sleepIslandId[bodyIndex] = sleepIslandId;

        // preUpdate no longer refreshes render-old values for this body.
        bodies.renderOldCom[bodyIndex] = bodies.com[bodyIndex];
        bodies.renderOldRotation[bodyIndex] = bodies.rotation[bodyIndex];
        bodies.renderRotationWrapCount[bodyIndex] = Real(0);

        bodyIndex = moveBodyToAdjacentGroup<BodyGroup::Dynamic, BodyGroup::Sleeping>(bodyIndex);

        moveBodyColliders(bodyIndex, BodyGroup::Sleeping);

        for (BodyAttachment& attachment : bodies.attachments[bodyIndex])
        {
            moveConstraintToGroup(attachment.type, attachment.objectIndex, ConstraintGroup::Sleeping);
        }

        sleepIslands.addMember(sleepIslandId, bodies.handleAtUnchecked(bodyIndex));
        sleptSincePass = true;
        return bodyIndex;
    }

    ObjectDenseIndex ObjectManager::wakeOne(ObjectDenseIndex bodyIndex)
    {
        if (!bodies.inGroup(bodyIndex, BodyGroup::Sleeping)) [[unlikely]] return bodyIndex;

        bodies.sleepingTimer[bodyIndex] = 0.0f;

        bodyIndex = moveBodyToAdjacentGroup<BodyGroup::Sleeping, BodyGroup::Dynamic>(bodyIndex);

        moveBodyColliders(bodyIndex, BodyGroup::Dynamic);

        for (BodyAttachment& attachment : bodies.attachments[bodyIndex])
        {
            moveConstraintToGroup(attachment.type, attachment.objectIndex, ConstraintGroup::Active);
        }

        return bodyIndex;
    }

    ObjectDenseIndex ObjectManager::wakeBody(ObjectDenseIndex bodyIndex)
    {
        if (!bodies.inGroup(bodyIndex, BodyGroup::Sleeping)) [[unlikely]] return bodyIndex;

        // Other members move too, so track this body by handle.
        const uint32_t islandId = bodies.sleepIslandId[bodyIndex];
        const Handle handle = bodies.handleAtUnchecked(bodyIndex);
        wakeSleepIslands(std::span<const uint32_t>(&islandId, 1));
        return bodies.indexOfUnchecked(handle);
    }

    void ObjectManager::wakeSleepIslands(std::span<const uint32_t> ids)
    {
        if (ids.empty() || bodies.range(BodyGroup::Sleeping).empty()) return;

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
                wakeScratch.push_back(bodies.indexOfUnchecked(handle));
            }
            sleepIslands.release(id);
        }

        // Indices are resolved once and ordered, so each move swaps only with the boundary-side body.
        std::sort(wakeScratch.begin(), wakeScratch.end());
        forEachNearestBoundaryFirst<false>(wakeScratch, [this](ObjectDenseIndex index) { wakeOne(index); });
    }

    void ObjectManager::wakeAllBodies()
    {
        if (bodies.range(BodyGroup::Sleeping).empty()) return;

        wakeIdScratch.clear();
        sleepIslands.appendLiveIds(wakeIdScratch);
        wakeSleepIslands(wakeIdScratch);
    }

    void ObjectManager::wakeCollectedIslandIds()
    {
        if (wakeIdScratch.empty()) return;
        wakeSleepIslands(wakeIdScratch);
    }

    void ObjectManager::updateSleeping(
        ScratchPool& scratchPool,
        float deltaTime, Real speedThreshold, float sleepTimeThreshold,
        uint32_t islandCount, const Interactivity::BodyHolder& holder
    )
    {
        TRACY_SCOPE_N("Update sleeping");

        auto result = SleepDetector::findSleepyBodies(
            scratchPool, bodies, deltaTime, speedThreshold, sleepTimeThreshold, islandCount, holder, sleepIslands
        );

        if (result.sleepyBodies.data() == nullptr || result.sleepyBodies.empty()) return;

        forEachNearestBoundaryFirst<true>(result.sleepyBodies, [this, &result](ObjectDenseIndex index)
            {
                sleepBody(index, result.getSleepIslandId(bodies.islandId[index]));
            });
    }

    std::span<const uint32_t> ObjectManager::takeWokenIslandIds()
    {
        return sleepIslands.takeWokenIds();
    }

    bool ObjectManager::hasWokenIslands() const noexcept
    {
        return sleepIslands.hasWokenIds();
    }

    bool ObjectManager::consumeSleptFlag() noexcept
    {
        const bool slept = sleptSincePass;
        sleptSincePass = false;
        return slept;
    }

    void ObjectManager::collectSleepMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const noexcept
    {
        const uint32_t root = memoryTracking.createNode("ObjectSleepManager", 0, parentNodeIndex);

        memoryTracking.createNode("Wake scratch", getVectorMemoryUsage(wakeScratch), root);
        memoryTracking.createNode("Wake id scratch", getVectorMemoryUsage(wakeIdScratch), root);
        memoryTracking.createNode("Sleep islands", sleepIslands.getMemoryUsage(), root);
    }
}