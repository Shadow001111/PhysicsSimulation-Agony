#pragma once
#include "Types/FloatingPoint.h"

#include "Ecstasy/Simd.h"

namespace PS_AGONY_COMMON
{
	// Import Ecstasy Simd.
	template<
		Ecstasy::Simd::SimdElement T,
		size_t Bits = Ecstasy::Simd::REG_WIDTH_FOR<T>
	>
	using SimdReg = Ecstasy::Simd::Simd<T, Bits>;

	namespace Simd = Ecstasy::Simd;

	// Aliases.
	using RealV = SimdReg<Real>;
	using I32V = SimdReg<int32_t>;

	// Fits exactly 4 elements.
	using RealV4 = SimdReg<Real, sizeof(Real) * 32>;
	using I32V4 = SimdReg<int32_t, sizeof(int32_t) * 32>;
	using U32V4 = SimdReg<uint32_t, sizeof(uint32_t) * 32>;

	// Integer has same bit size as Real.
	using RealIntV = std::conditional_t<sizeof(Real) == 8,
		SimdReg<int64_t>,
		SimdReg<int32_t>>;

	using RealIntV4 = std::conditional_t<sizeof(Real) == 8,
		SimdReg<int64_t, sizeof(Real) * 32>,
		SimdReg<int32_t, sizeof(Real) * 32>>;

	// Builds a 4-lane vector in registers. 'a' goes to lane 0 (Simd::set loads in reverse order).
	inline RealV4 makeReal4(Real a, Real b, Real c, Real d)
	{
		return Simd::set<Real, RealV4::bits>(d, c, b, a);
	}
}