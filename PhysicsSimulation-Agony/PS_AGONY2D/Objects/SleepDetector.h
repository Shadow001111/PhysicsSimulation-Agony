#pragma once
#include "SleepIslands.h"

#include "PS_AGONY2D/Objects/SoA/BodySoA.h"
#include "PS_AGONY2D/Interactivity/BodyHolder.h"

#include <cstdint>
#include <span>

namespace PS_AGONY2D
{
	// Decides which Dynamic bodies are ready to sleep.
	class SleepDetector
	{
		CacheLineAlignedVector<ObjectDenseIndex> sleepyBodies;
		CacheLineAlignedVector<uint32_t> islandSleepFlags; // 0 = stays awake, 1 = may sleep, >= 2 = assigned sleep island id.
	public:
		// Advances sleep timers and returns the bodies (ascending) of every island that is quiet long enough.
		// Islands containing held bodies stay awake. Each returned island gets a new sleep island id.
		std::span<const ObjectDenseIndex> findSleepyBodies(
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
		) const;

		// Valid for islands of the bodies returned by the last findSleepyBodies.
		uint32_t getSleepIslandId(ObjectDenseIndex islandIndex) const noexcept;

		size_t getMemoryUsage() const noexcept;
	};
}