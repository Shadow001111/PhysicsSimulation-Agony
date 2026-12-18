#pragma once
#include <cstdint>

#include "PS_AGONY2D/Macros/EnumOperators.h"

namespace PS_AGONY2D
{
	// Dense order [Inactive][Sleeping][Active][Unused], ascending by change frequency like BodyGroup.
	// Inactive: every body of the constraint is static. Sleeping: reserved, not implemented yet.
	enum class ConstraintGroup : uint8_t { Inactive, Sleeping, Active, Unused };

    ENUM_CLASS_STEP_OPERATORS(ConstraintGroup)
}
