#pragma once
#include "PS_AGONY2D/Types/Types.h"

#include "Ecstasy/Simd.h"

namespace PS_AGONY2D
{
	// Import Ecstasy Simd.
	template<
		Ecstasy::Simd::SimdElement T,
		size_t Bits = Ecstasy::Simd::REG_WIDTH_FOR<T>
	>
	using SimdReg = Ecstasy::Simd::Simd<T, Bits>;

	namespace Simd = Ecstasy::Simd;

	// Aliases.
	using RealSimd = SimdReg<Real>;
	using I32Simd = SimdReg<int32_t>;

	// Fits exactly 4 elements.
	using Real4Simd = SimdReg<Real, sizeof(Real) * 32>;
	using I32_4Simd = SimdReg<int32_t, sizeof(int32_t) * 32>;

	// Integer has same bit size as Real.
	using RealSizedIntSimd = std::conditional_t<sizeof(Real) == 8,
		SimdReg<int64_t>,
		SimdReg<int32_t>>;

	using RealSizedInt4Simd = std::conditional_t<sizeof(Real) == 8,
		SimdReg<int64_t, sizeof(Real) * 32>,
		SimdReg<int32_t, sizeof(Real) * 32>>;

	// Builds a 4-lane vector in registers. 'a' goes to lane 0 (Simd::set loads in reverse order).
	inline SimdReg<Real, sizeof(Real) * 32> makeReal4(Real a, Real b, Real c, Real d)
	{
		return Simd::set<Real, sizeof(Real) * 32>(d, c, b, a);
	}
}