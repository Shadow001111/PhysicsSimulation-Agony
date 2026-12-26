#pragma once
#include <cstdint>

namespace PS_AGONY_COMMON
{
	enum class ExecutionPolicy : uint8_t
	{
		Auto,
		ForceSingleThreaded,
		ForceMultiThreaded
	};
}