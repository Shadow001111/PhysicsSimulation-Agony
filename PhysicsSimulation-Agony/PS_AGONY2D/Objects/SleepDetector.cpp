#include "SleepDetector.h"

#include "PS_AGONY2D/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

#include <algorithm>
#include <cmath>

namespace PS_AGONY2D
{
    std::span<const ObjectDenseIndex> SleepDetector::findSleepyBodies(
        BodySoA& bodies,
        float deltaTime,
        Real speedThreshold,
        float sleepTimeThreshold,
        const IslandBuilder& islandBuilder,
        const Interactivity::BodyHolder& holder,
        SleepIslands& sleepIslands
    )
    {
        const IndexRange dynamic = bodies.range(BodyGroup::Dynamic);
        if (dynamic.empty()) return {};

        TRACY_SCOPE_N("Find sleepy bodies");
        
        float* ECSTASY_RESTRICT sleepingTimerPtr = bodies.sleepingTimer.data();
        const Vec2* ECSTASY_RESTRICT velocityPtr = bodies.velocity.data();
        const Real* ECSTASY_RESTRICT angularVelocityPtr = bodies.angularVelocity.data();
        const Real* ECSTASY_RESTRICT boundRadiusPtr = bodies.boundRadius.data();
        const ObjectDenseIndex* islandIndexPtr = bodies.islandId.data();

        // Bodies woken after the islands were built have NO_ISLAND: they map to a trailing slot that stays 0.
        const uint32_t islandCount = islandBuilder.getIslandCount();
        islandSleepFlags.assign(size_t(islandCount) + 1, 1u);
        uint32_t* const flags = islandSleepFlags.data();
        flags[islandCount] = 0;

        // Timers, and AND-reduce readiness per island.
        // TODO: Use SIMD.
        for (ObjectDenseIndex bodyIndex = dynamic.begin; bodyIndex < dynamic.end; bodyIndex++)
        {
            const Vec2 velocity = velocityPtr[bodyIndex];
            const Real speed =
                std::sqrt(velocity.x * velocity.x + velocity.y * velocity.y) +
                std::fabs(angularVelocityPtr[bodyIndex]) * boundRadiusPtr[bodyIndex];

            const bool quietMask = speed <= speedThreshold;

            const float timer = (sleepingTimerPtr[bodyIndex] + deltaTime) * float(quietMask);
            sleepingTimerPtr[bodyIndex] = timer;

            // TODO: Check if 'std::min' is needed here and in other lines too.
            const uint32_t flagIndex = std::min<uint32_t>(islandIndexPtr[bodyIndex], islandCount);

            flags[flagIndex] &= uint32_t(quietMask) & uint32_t(timer >= sleepTimeThreshold);
        }

        for (const Interactivity::BodyHolder::HeldBody& held : holder.heldBodies)
        {
            const ObjectDenseIndex bodyIndex = bodies.indexOfUnchecked(held.body);
            if (bodyIndex - dynamic.begin < dynamic.size())
            {
                const uint32_t flagIndex = std::min<uint32_t>(islandIndexPtr[bodyIndex], islandCount);
                flags[flagIndex] = 0;
            }
        }

        sleepyBodies.clear();
        for (ObjectDenseIndex bodyIndex = dynamic.begin; bodyIndex < dynamic.end; bodyIndex++)
        {
            const uint32_t flagIndex = std::min<uint32_t>(islandIndexPtr[bodyIndex], islandCount);
            uint32_t& flag = flags[flagIndex];
            if (flag == 0) continue;
            if (flag == 1) flag = sleepIslands.newIslandId();
            sleepyBodies.push_back(bodyIndex);
        }

        return sleepyBodies;
    }

    uint32_t SleepDetector::getSleepIslandId(ObjectDenseIndex islandIndex) const noexcept
    {
        return islandSleepFlags[islandIndex];
    }

    size_t SleepDetector::getMemoryUsage() const noexcept
    {
        return getVectorMemoryUsage(sleepyBodies) + getVectorMemoryUsage(islandSleepFlags);
    }
}
