#pragma once
#include "SleepIslands.h"

#include "PS_AGONY2D/Objects/AllObjectSoA.h"
#include "PS_AGONY2D/Types/Types.h"
#include "PS_AGONY2D/IslandBuilder.h"
#include "PS_AGONY2D/Interactivity/BodyHolder.h"

#include <cstdint>
#include <span>
#include <vector>

namespace PS_AGONY2D
{
	// Decides which Dynamic bodies are ready to sleep.
	class SleepDetector
	{
	public:
		// Advances sleep timers and returns the bodies (ascending) of every island that is quiet long enough.
		// Islands containing held bodies stay awake. Each returned island gets a new sleep island id.
		std::span<const ObjectDenseIndex> findSleepyBodies(
			BodySoA& bodies, float deltaTime, Real speedThreshold, float sleepTimeThreshold,
			const IslandBuilder& islandBuilder, const Interactivity::BodyHolder& holder,
			SleepIslands& sleepIslands
		);

		// Valid for islands of the bodies returned by the last findSleepyBodies.
		uint32_t getSleepIslandId(ObjectDenseIndex islandIndex) const noexcept;

		size_t getMemoryUsage() const noexcept;

	private:
		std::vector<ObjectDenseIndex> sleepyBodies;
		std::vector<uint32_t> islandSleepFlags; // 0 = stays awake, 1 = may sleep, >= 2 = assigned sleep island id.
	};
}
