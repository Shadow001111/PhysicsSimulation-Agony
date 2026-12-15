#pragma once
#include "Types/Types.h"

#include "PS_AGONY2D/Simd.h"

#include "Ecstasy/Core/Portability.h"

#include <utility>

namespace PS_AGONY2D::FastCosSin
{
	// Requirment to use these functions: Angles/rotations must be in range [0; 2pi).

	void simd(
		const RealSimd& inAngle,
		RealSimd& outCos,
		RealSimd& outSin
	);

	// Returns { cos, sin }.
	std::pair<Real, Real> single(const Real inAngle);

	void array(
		const Real* ECSTASY_RESTRICT inAngleArray,
		Real* ECSTASY_RESTRICT outCosArray,
		Real* ECSTASY_RESTRICT outSinArray,
		size_t size
	);
}
