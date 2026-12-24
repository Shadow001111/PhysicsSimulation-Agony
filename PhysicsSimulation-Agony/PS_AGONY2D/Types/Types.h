#pragma once
#include "Common/Types/Dense.h"
#include "Common/Types/FloatingPoint.h"
#include "Common/Types/Types.h"

#include <cstdint>

namespace PS_AGONY2D
{
	using namespace PS_AGONY_COMMON;

	enum class ColliderShapeType : uint8_t
	{
		Circle,
		Box,
		Polygon,
		Capsule,
		COUNT
	};

	struct AABB
	{
		Real minX, maxX, minY, maxY;
	};

	enum class ConstraintType : uint16_t
	{
		Spring,
		RevoluteJoint,
		PrismaticJoint,
		SliderJoint,
		Motor,
		COUNT
	};

	struct BodyAttachment
	{
		ConstraintType type;
		DenseIndex objectIndex;
	};
}