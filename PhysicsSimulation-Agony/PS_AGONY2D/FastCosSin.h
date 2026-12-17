#pragma once
#include "Types/Types.h"

#include "PS_AGONY2D/Simd.h"

#include "Ecstasy/Core/Portability.h"

namespace PS_AGONY2D::FastCosSin
{
	// Requirment to use these functions: Angles/rotations must be in range [0; 2pi).

	// Returns { cos, sin }.
	Vec2 scalar(const Real inAngle);

	void simd(
		const RealV& inAngle,
		RealV& outCos,
		RealV& outSin
	);

	void simdInterleaved(
		const RealV& inAngle,
		RealV& outA,
		RealV& outB
	);

	void array(
		const Real* ECSTASY_RESTRICT inAngleArray,
		Real* ECSTASY_RESTRICT outCosArray,
		Real* ECSTASY_RESTRICT outSinArray,
		size_t size
	);

	void arrayInterleaved(
		const Real* ECSTASY_RESTRICT inAngleArray,
		Vec2* ECSTASY_RESTRICT outCosSinArray,
		size_t size
	);
}
