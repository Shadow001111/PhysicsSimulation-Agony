#pragma once
#include "Common/Types/Dense.h"
#include "Common/Constraints/ConstraintType.h"

namespace PS_AGONY_COMMON
{
	struct BodyAttachment
	{
		ConstraintTypeId type;
		DenseIndex objectIndex;
	};
}
