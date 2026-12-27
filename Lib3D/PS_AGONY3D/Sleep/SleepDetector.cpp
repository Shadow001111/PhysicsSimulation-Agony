#include "SleepDetector.h"

#include "Common/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

#include <algorithm>
#include <cmath>

namespace PS_AGONY3D
{
	namespace
	{
		// Fastest point of the body must not exceed the threshold.
		inline bool isQuiet(const Vec3& velocity, const Vec3& angularVelocity, Real boundRadius, Real speedThreshold) noexcept
		{
			const Real quietLimit = speedThreshold - glm::length(angularVelocity) * boundRadius;
			return (quietLimit >= Real(0)) && (glm::dot(velocity, velocity) <= quietLimit * quietLimit);
		}
	}

	SleepDetector::Result SleepDetector::findSleepyBodies(
		ScratchPool& scratchPool,
		BodySoA& bodies,
		float deltaTime,
		Real speedThreshold,
		float sleepTimeThreshold,
		uint32_t islandCount,
		const Interactivity::BodyHolder& holder,
		SleepIslands& sleepIslands
	)
	{
		const IndexRange dynamicRange = bodies.range(BodyGroup::Dynamic);
		if (dynamicRange.empty())
		{
			return {};
		}

		TRACY_SCOPE_N("Find sleepy bodies");

		float* ECSTASY_RESTRICT sleepingTimerPtr = bodies.sleepingTimer.data();
		const Vec3* ECSTASY_RESTRICT velocityPtr = bodies.velocity.data();
		const Vec3* ECSTASY_RESTRICT angularVelocityPtr = bodies.angularVelocity.data();
		const Real* ECSTASY_RESTRICT boundRadiusPtr = bodies.boundRadius.data();
		const uint32_t* ECSTASY_RESTRICT islandIndexPtr = bodies.islandId.data();

		Result result{};

		result.sleepyBodies = scratchPool.acquireDynamic<DenseIndex>(dynamicRange.size() / 4);
		result.islandSleepFlags = scratchPool.acquireSpan<uint32_t>(size_t(islandCount) + 1);

		std::ranges::fill(result.islandSleepFlags.view(), 1u);
		result.islandSleepFlags[0] = 0;

		// Flag slot = islandId + 1, in 32 bits: NO_ISLAND wraps to slot 0, which stays 0.
		uint32_t* ECSTASY_RESTRICT islandFlagPtr = result.islandSleepFlags.data();

		// Zero timer (not quiet) never passes, so a zero threshold needs a strict compare.
		const float timerGate = std::fmax(sleepTimeThreshold, 0.0f);

		// Timers, and AND-reduce readiness per island.
		// Note: Slower with SIMD.
		for (DenseIndex bodyIndex = dynamicRange.begin; bodyIndex < dynamicRange.end; bodyIndex++)
		{
			const bool quietMask = isQuiet(
				velocityPtr[bodyIndex], angularVelocityPtr[bodyIndex], boundRadiusPtr[bodyIndex], speedThreshold
			);

			const float timer = (sleepingTimerPtr[bodyIndex] + deltaTime) * float(quietMask);
			sleepingTimerPtr[bodyIndex] = timer;

			islandFlagPtr[islandIndexPtr[bodyIndex] + 1] &= uint32_t(timer > timerGate);
		}

		for (const Interactivity::BodyHolder::HeldBody& held : holder.heldBodies)
		{
			const DenseIndex bodyIndex = bodies.indexOf(held.body);
			if (bodyIndex - dynamicRange.begin < dynamicRange.size())
			{
				islandFlagPtr[islandIndexPtr[bodyIndex] + 1] = 0;
			}
		}

		for (DenseIndex bodyIndex = dynamicRange.begin; bodyIndex < dynamicRange.end; bodyIndex++)
		{
			uint32_t& islandFlag = islandFlagPtr[islandIndexPtr[bodyIndex] + 1];
			if (islandFlag == 0)
			{
				continue;
			}
			if (islandFlag == 1)
			{
				islandFlag = sleepIslands.newIslandId();
			}
			result.sleepyBodies.push_back(bodyIndex);
		}

		return result;
	}

	void SleepDetector::getQuietMask(
		std::vector<uint8_t>& outMask,
		const BodySoA& bodies,
		Real speedThreshold
	)
	{
		const IndexRange dynamicRange = bodies.range(BodyGroup::Dynamic);
		outMask.resize(dynamicRange.size());
		if (dynamicRange.empty())
		{
			return;
		}

		TRACY_SCOPE_N("Get quiet mask");

		const Vec3* ECSTASY_RESTRICT velocityPtr = bodies.velocity.data() + dynamicRange.begin;
		const Vec3* ECSTASY_RESTRICT angularVelocityPtr = bodies.angularVelocity.data() + dynamicRange.begin;
		const Real* ECSTASY_RESTRICT boundRadiusPtr = bodies.boundRadius.data() + dynamicRange.begin;

		for (DenseIndex maskIndex = 0; maskIndex < dynamicRange.size(); maskIndex++)
		{
			outMask[maskIndex] = isQuiet(
				velocityPtr[maskIndex], angularVelocityPtr[maskIndex], boundRadiusPtr[maskIndex], speedThreshold
			);
		}
	}
}
