#pragma once
#include "PS_AGONY2D/Types/Types.h"

#include "Ecstasy/Core/Simd.h"

namespace PS_AGONY2D
{
	using Ecstasy::Core::Simd;

	using RealSimd = Simd<Real>;

	// Fits exactly 4 Reals.
	using Real4Simd = Ecstasy::Core::Simd<Real, sizeof(Real) * 32>;

	// Integer has same bit size as Real.
	using RealSizedIntSimd = std::conditional_t<sizeof(Real) == 8,
		Ecstasy::Core::Simd<int64_t>,
		Ecstasy::Core::Simd<int32_t>>;

	// Builds a 4-lane vector in registers. 'a' goes to lane 0 (Simd::set loads in reverse order).
	inline Simd<Real, sizeof(Real) * 32> makeReal4(Real a, Real b, Real c, Real d)
	{
		return Simd<Real, sizeof(Real) * 32>::set(d, c, b, a);
	}
}