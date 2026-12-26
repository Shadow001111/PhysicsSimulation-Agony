#pragma once
#include "Common/Sleep/SleepIslands.h"
#include "Common/ScratchStorage/ScratchPool.h"

#include "PS_AGONY3D/Objects/SoA/BodySoA.h"
#include "PS_AGONY3D/Interactivity/BodyHolder.h"

#include <cstdint>
#include <vector>

namespace PS_AGONY3D::SleepDetector
{
	using namespace PS_AGONY_COMMON;

	struct Result
	{
		DynamicScratch<DenseIndex> sleepyBodies;
		ScratchSpan<uint32_t> islandSleepFlags; // 0 = stays awake, 1 = may sleep, >= 2 = assigned sleep island id.

		uint32_t getSleepIslandId(DenseIndex islandIndex) const noexcept
		{
			return islandSleepFlags[islandIndex + 1];
		}
	};

	// Advances sleep timers and returns the bodies (ascending) of every island that is quiet long enough.
	// Islands containing held bodies stay awake. Each returned island gets a new sleep island id.
	Result findSleepyBodies(
		ScratchPool& scratchPool,
		BodySoA& bodies,
		float deltaTime,
		Real speedThreshold,
		float sleepTimeThreshold,
		uint32_t islandCount,
		const Interactivity::BodyHolder& holder,
		SleepIslands& sleepIslands
	);

	// Fills 'outMask' array. True if body is slow enough to sleep.
	void getQuietMask(
		std::vector<uint8_t>& outMask,
		const BodySoA& bodies,
		Real speedThreshold
	);
}
