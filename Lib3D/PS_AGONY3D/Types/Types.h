#pragma once
#include "Common/Types/BodyAttachment.h"
#include "Common/Types/ColliderShapeTypeId.h"
#include "Common/Types/Dense.h"
#include "Common/Types/FloatingPoint.h"

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	enum class ColliderShapeType : ColliderShapeTypeId
	{
		Sphere,
		Box,
		COUNT
	};

	enum class ConstraintType : ConstraintTypeId
	{
		Spring,
		COUNT
	};
}
