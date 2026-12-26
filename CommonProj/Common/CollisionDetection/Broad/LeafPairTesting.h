#pragma once
#include "Common/Simd.h"
#include "Common/Math.h"
#include "Common/Types/Dense.h"
#include "Common/ScratchStorage/DynamicScratch.h"

#include <array>
#include <cstdint>

namespace PS_AGONY_COMMON::BroadPhaseInternal::LeafPairTesting
{
	inline constexpr uint32_t upperTriMask(uint32_t i, uint32_t laneBase, uint32_t laneCount, uint32_t allLanesMask)
	{
		if (i < laneBase)
		{
			return allLanesMask;
		}
		if (i >= laneBase + laneCount)
		{
			return 0u;
		}
		const uint32_t offset = i - laneBase;
		return (allLanesMask << (offset + 1)) & allLanesMask;
	}

	template<uint32_t Width, uint32_t Height>
	constexpr auto makeMaskArray()
	{
		constexpr uint32_t LANES = RealV::lanes;
		constexpr uint32_t ALL_LANES_MASK = (1u << LANES) - 1u;
		constexpr uint32_t LANES_LOG2 = Math::ceilLog2(LANES);

		std::array<std::array<uint32_t, Height>, Width> masks{};
		for (uint32_t i = 0; i < Width; i++)
		{
			for (uint32_t j = 0; j < Height; j++)
			{
				masks[i][j] = upperTriMask(i, j << LANES_LOG2, LANES, ALL_LANES_MASK);
			}
		}
		return masks;
	}

	inline constexpr uint32_t LEAF_TEST_LANES = RealV::lanes;
	inline constexpr uint32_t LEAF_TEST_LANES_LOG2 = Math::ceilLog2(LEAF_TEST_LANES);
	inline constexpr size_t PAIR_PUSH_BUFFER_CAPACITY = 256;

	// Batches DensePair writes and flushes them to 'dest' in bulk. One instance per thread.
	struct PairPushBuffer
	{
		DensePair buffer[PAIR_PUSH_BUFFER_CAPACITY];
		uint32_t size = 0;
		DynamicScratch<DensePair>& dest;

		explicit PairPushBuffer(DynamicScratch<DensePair>& destIn) noexcept : dest(destIn) {}

		inline void push(DenseIndex a, DenseIndex b) noexcept
		{
			buffer[size++] = { a, b };
			if (size == PAIR_PUSH_BUFFER_CAPACITY)
			{
				flush();
			}
		}

		inline void flush() noexcept
		{
			dest.insert(dest.end(), buffer, buffer + size);
			size = 0;
		}
	};
}
