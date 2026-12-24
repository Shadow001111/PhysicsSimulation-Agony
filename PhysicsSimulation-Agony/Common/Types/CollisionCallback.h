#pragma once
#include "Common/Types/FloatingPoint.h"

#include <cstdint>
#include <limits>

namespace PS_AGONY_COMMON
{
	// 0 is reserved: "no collision callback".
	using CollisionCallbackIndex = uint16_t;

	// Collider default: never fires.
	inline constexpr Real NO_COLLISION_EVENT_THRESHOLD = std::numeric_limits<Real>::max();
}
