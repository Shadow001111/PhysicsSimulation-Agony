#pragma once
#include "Common/Constraints/ConstraintType.h"

namespace PS_AGONY2D
{
	using namespace PS_AGONY_COMMON;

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
