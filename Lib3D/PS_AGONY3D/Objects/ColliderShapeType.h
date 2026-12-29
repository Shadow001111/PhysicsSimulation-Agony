#pragma once
#include "Common/Objects/ColliderShapeType.h"

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	enum class ColliderShapeType : ColliderShapeTypeId
	{
		Sphere,
		Box,
		Polyhedron,
		Capsule,
		COUNT
	};

	static constexpr size_t COLLIDER_SHAPE_TYPE_COUNT = static_cast<size_t>(ColliderShapeType::COUNT);
}