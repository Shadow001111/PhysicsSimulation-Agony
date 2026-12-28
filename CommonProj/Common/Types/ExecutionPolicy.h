#pragma once
#include <cstdint>

namespace PS_AGONY_COMMON
{
	struct ExecutionPolicy
	{
		uint32_t maxWorkerCount = -1;

		ExecutionPolicy(uint32_t w) :
			maxWorkerCount(w)
		{}
	};
}