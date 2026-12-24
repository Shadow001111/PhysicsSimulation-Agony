#pragma once
#include "Common/Types/BodyAttachment.h"
#include "Common/Types/ColliderShapeTypeId.h"
#include "Common/Types/Dense.h"
#include "Common/Types/FloatingPoint.h"

#include <cstdint>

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

	struct AABB
	{
		Real minX, maxX, minY, maxY;
	};

	enum class ConstraintType : ConstraintTypeId
	{
		Spring,
		RevoluteJoint,
		PrismaticJoint,
		SliderJoint,
		Motor,
		COUNT
	};
}