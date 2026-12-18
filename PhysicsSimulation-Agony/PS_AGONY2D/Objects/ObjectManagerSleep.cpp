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
        if (!bodies.inGroup(bodyIndex, BodyGroup::Dynamic)) [[unlikely]] return bodyIndex;

        // Callers sleeping a whole island pass its shared id (>= 2). 0 means a standalone body: fresh id.
        if (sleepIslandId == 0) sleepIslandId = newSleepIslandId();
        bodies.sleepIslandId[bodyIndex] = sleepIslandId;

        // preUpdate no longer refreshes render-old values for this body.
        bodies.renderOldCom[bodyIndex] = bodies.com[bodyIndex];
        bodies.renderOldRotation[bodyIndex] = bodies.rotation[bodyIndex];
        bodies.renderRotationWrapCount[bodyIndex] = Real(0);
        bodies.sleepingTimer[bodyIndex] = 0.0f;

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
        bodies.sleepIslandId[bodyIndex] = 0;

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

        const uint32_t islandId = bodies.sleepIslandId[bodyIndex];
        if (islandId == 0) [[unlikely]] return wakeOne(bodyIndex);

        // Other members move too, so track this body by handle.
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
            std::span<const Handle> members = sleepIslands.findMembers(id);
            if (members.empty()) continue; // Unknown or duplicate id.

            for (const Handle handle : members)
            {
                const ObjectDenseIndex index = bodies.indexOf(handle);
                if (index != Handle::NULL_DENSE_INDEX) [[likely]] wakeScratch.push_back(index);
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

        // Standalone sleeping bodies.
        for (IndexRange sleeping = bodies.range(BodyGroup::Sleeping); !sleeping.empty(); sleeping = bodies.range(BodyGroup::Sleeping))
        {
            wakeOne(sleeping.begin);
        }
    }

    void ObjectManager::wakeCollectedIslandIds()
    {
        if (wakeIdScratch.empty()) return;
        wakeSleepIslands(wakeIdScratch);
    }

    void ObjectManager::updateSleeping(
        float deltaTime, Real speedThreshold, float sleepTimeThreshold,
        const IslandBuilder& islandBuilder, const Interactivity::BodyHolder& holder
    )
    {
        const std::span<const ObjectDenseIndex> sleepyBodies = sleepDetector.findSleepyBodies(
            bodies, deltaTime, speedThreshold, sleepTimeThreshold, islandBuilder, holder, sleepIslands
        );

        forEachNearestBoundaryFirst<true>(sleepyBodies, [this](ObjectDenseIndex index)
            {
                sleepBody(index, sleepDetector.getSleepIslandId(bodies.islandId[index]));
            });
    }

    uint32_t ObjectManager::newSleepIslandId()
    {
        return sleepIslands.newIslandId();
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

    size_t ObjectManager::getSleepMemoryUsage() const noexcept
    {
        return
            getVectorMemoryUsage(wakeScratch) +
            getVectorMemoryUsage(wakeIdScratch) +
            sleepDetector.getMemoryUsage() +
            sleepIslands.getMemoryUsage();
    }
}
