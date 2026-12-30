#pragma once
#include "Common/Types/FloatingPoint.h"

namespace PS_AGONY3D
{
	// Numeric tolerances.
	constexpr Real ZERO_DIVISION_BOUNDARY = 1e-4;
	constexpr Real ZERO_DIVISION_BOUNDARY_SQUARED = 1e-8;
	constexpr Real SAT_EPSILON = 1e-4;

	// Inscribed sphere culling. Both only make it more conservative.
	constexpr Real INNER_RADIUS_MARGIN = Real(1e-4);
	constexpr Real CULL_PARALLEL_SIN_SQUARED = Real(1e-4);

	// Fallback normal for coincident circle centers.
	constexpr Vec3 DEFAULT_NORMAL = { 1, 0, 0 };

	// Threading.
	constexpr size_t PAIRS_PER_WORKER = 3000;
	constexpr size_t LOAD_BALANCING_FACTOR = 4;

	// Manifolds and contact ids.
	constexpr size_t MAX_CONTACTS_PER_MANIFOLD = 4;
	constexpr uint32_t REFERENCE_BODY_TAG = 0x80000000u;

	// Below this, capsule axes count as parallel (2 contacts).
	constexpr Real CAPSULE_PARALLEL_SIN_SQUARED = Real(1e-3);
}