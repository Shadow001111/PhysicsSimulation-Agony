#include "SleepDetector.h"

#include "PS_AGONY2D/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

#include <cmath>

namespace PS_AGONY2D
{
    std::span<const ObjectDenseIndex> SleepDetector::findSleepyBodies(
        BodySoA& bodies,
        float deltaTime,
        Real speedThreshold,
        float sleepTimeThreshold,
        uint32_t islandCount,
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
        const uint32_t* ECSTASY_RESTRICT islandIndexPtr = bodies.islandId.data();

        // Flag slot = islandId + 1. NO_ISLAND (bodies woken after the islands were built) wraps to slot 0, which stays 0.

        islandSleepFlags.assign(size_t(islandCount) + 1, 1u);
        islandSleepFlags[0] = 0;

        uint32_t* const ECSTASY_RESTRICT shiftedIslandFlags = islandSleepFlags.data() + 1;

        // Zero timer (not quiet) never passes, so a zero threshold needs a strict compare.
        const float timerGate = std::fmax(sleepTimeThreshold, 0.0f);

        // Timers, and AND-reduce readiness per island.
        // Note: Slower with SIMD.
        for (ObjectDenseIndex bodyIndex = dynamic.begin; bodyIndex < dynamic.end; bodyIndex++)
        {
            const Vec2 velocity = velocityPtr[bodyIndex];
            const Real speedSquared = velocity.x * velocity.x + velocity.y * velocity.y;
            const Real quietLimit = speedThreshold - std::fabs(angularVelocityPtr[bodyIndex]) * boundRadiusPtr[bodyIndex];

            const bool quietMask = (quietLimit >= Real(0)) && (speedSquared <= quietLimit * quietLimit);

            const float timer = (sleepingTimerPtr[bodyIndex] + deltaTime) * float(quietMask);
            sleepingTimerPtr[bodyIndex] = timer;

            shiftedIslandFlags[islandIndexPtr[bodyIndex]] &= uint32_t(timer > timerGate);
        }

        for (const Interactivity::BodyHolder::HeldBody& held : holder.heldBodies)
        {
            const ObjectDenseIndex bodyIndex = bodies.indexOfUnchecked(held.body);
            if (bodyIndex - dynamic.begin < dynamic.size())
            {
                shiftedIslandFlags[islandIndexPtr[bodyIndex]] = 0;
            }
        }

        sleepyBodies.clear();
        for (ObjectDenseIndex bodyIndex = dynamic.begin; bodyIndex < dynamic.end; bodyIndex++)
        {
            uint32_t& flag = shiftedIslandFlags[islandIndexPtr[bodyIndex]];
            if (flag == 0) continue;
            if (flag == 1) flag = sleepIslands.newIslandId();
            sleepyBodies.push_back(bodyIndex);
        }

        return sleepyBodies;
    }

    void SleepDetector::getQuietMask(
        std::vector<uint8_t>& outMask,
        const BodySoA& bodies,
        Real speedThreshold
    )  const
    {
        const IndexRange dynamic = bodies.range(BodyGroup::Dynamic);
        outMask.resize(dynamic.size());
        if (dynamic.empty()) return;

        TRACY_SCOPE_N("Get quiet mask");

        const Vec2* ECSTASY_RESTRICT velocityPtr = bodies.velocity.data() + dynamic.begin;
        const Real* ECSTASY_RESTRICT angularVelocityPtr = bodies.angularVelocity.data() + dynamic.begin;
        const Real* ECSTASY_RESTRICT boundRadiusPtr = bodies.boundRadius.data() + dynamic.begin;

        for (ObjectDenseIndex i = 0; i < dynamic.size(); i++)
        {
            const Vec2 velocity = velocityPtr[i];
            const Real speedSquared = velocity.x * velocity.x + velocity.y * velocity.y;
            const Real quietLimit = speedThreshold - std::fabs(angularVelocityPtr[i]) * boundRadiusPtr[i];

            outMask[i] = (quietLimit >= Real(0)) && (speedSquared <= quietLimit * quietLimit);
        }
    }

    uint32_t SleepDetector::getSleepIslandId(ObjectDenseIndex islandIndex) const noexcept
    {
        return islandSleepFlags[islandIndex + 1];
    }

    size_t SleepDetector::getMemoryUsage() const noexcept
    {
        return getVectorMemoryUsage(sleepyBodies) + getVectorMemoryUsage(islandSleepFlags);
    }
}