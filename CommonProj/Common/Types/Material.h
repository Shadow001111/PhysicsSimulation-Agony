#pragma once
#include "Common/Types/FloatingPoint.h"

namespace PS_AGONY_COMMON
{
	struct Material
	{
		Real elasticity = 1.0;
		Real staticFriction = 0.0;
		Real dynamicFriction = 0.0;
	};
}
