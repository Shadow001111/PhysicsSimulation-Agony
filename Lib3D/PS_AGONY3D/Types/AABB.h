#pragma once
#include "Common/Types/FloatingPoint.h"

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	struct AABB
	{
		Real minX, maxX, minY, maxY, minZ, maxZ;
	};
}