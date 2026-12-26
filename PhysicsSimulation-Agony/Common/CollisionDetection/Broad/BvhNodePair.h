#pragma once
#include "Common/Math.h"

namespace PS_AGONY_COMMON
{
	struct BvhNodePair
	{
		uint32_t a, b;

		BvhNodePair swap() const noexcept { return { b, a }; }
	};
}