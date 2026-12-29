#pragma once
#include "Common/Objects/ColliderShapeType.h"

namespace PS_AGONY2D
{
	using namespace PS_AGONY_COMMON;

	enum class ColliderShapeType : ColliderShapeTypeId
	{
		Circle,
		Box,
		Polygon,
		Capsule,
		COUNT
	};

	inline constexpr size_t COLLIDER_SHAPE_TYPE_COUNT = static_cast<size_t>(ColliderShapeType::COUNT);
}