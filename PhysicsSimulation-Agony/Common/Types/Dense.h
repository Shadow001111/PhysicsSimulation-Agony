#pragma once
#include <cstdint>

namespace PS_AGONY_COMMON
{
	using DenseIndex = uint32_t;

	struct DensePair
	{
		DenseIndex a, b;
	};

	struct IndexRange
	{
		DenseIndex begin = 0;
		DenseIndex end = 0;

		DenseIndex size() const noexcept { return end - begin; }
		bool empty() const noexcept { return begin == end; }
	};

	using MaterialIndex = uint32_t;
}