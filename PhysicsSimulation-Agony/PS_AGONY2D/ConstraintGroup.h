#pragma once
#include <cstdint>

// TODO: Move to types or something.
namespace PS_AGONY2D
{
	// Dense order [Inactive][Sleeping][Active][Unused], ascending by change frequency like BodyGroup.
	// Inactive: every body of the constraint is static. Sleeping: reserved, not implemented yet.
	enum class ConstraintGroup : uint8_t { Inactive, Sleeping, Active, Unused };
}
