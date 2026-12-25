#pragma once
#include "Common/Types/GroupRanges.h"

#include "Common/Macros/EnumOperators.h"

#include <cstdint>

namespace PS_AGONY_COMMON
{
	// Dense order [Inactive][Sleeping][Active][Unused], ascending by change frequency like BodyGroup.
	// Inactive: every body of the constraint is static. Sleeping: attached to a sleeping body.
	enum class ConstraintGroup : uint8_t { Inactive, Sleeping, Active, Unused };

    ENUM_CLASS_STEP_OPERATORS(ConstraintGroup)
}
