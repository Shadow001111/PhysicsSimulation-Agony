#pragma once
#include "Common/Types/Dense.h"

#include <cstdint>

namespace PS_AGONY_COMMON
{
	// Each dimension defines its own ConstraintType enum on top of this.
	using ConstraintTypeId = uint16_t;

	struct BodyAttachment
	{
		ConstraintTypeId type;
		DenseIndex objectIndex;
	};
}
