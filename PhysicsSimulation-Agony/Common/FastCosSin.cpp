#include "FastCosSin.h"
#include "Constants.h"

#include <cmath>

namespace PS_AGONY_COMMON::FastCosSin
{
	namespace
	{
		constexpr Real coeff1 = -0.16666660917225948f;
		constexpr Real coeff2 = 0.0083330598295938887f;
		constexpr Real coeff3 = -0.000198071543858497f;
		constexpr Real coeff4 = 2.5977184259406059e-06f;

		constexpr int paritySignShift = sizeof(Real) * 8 - 1;

		constexpr Real shifter = sizeof(Real) == 4 ? 12582912.0f : 6755399441055744.0;
	}

	// Functions.

	Vec2 scalar(const Real angle)
	{
		int quadrantIndex = (int)std::lrintf(angle * Constants::INV_PI);
		Real quadrantF = Real(quadrantIndex);
		Real a = angle - quadrantF * Constants::PI;

		Real sign = Real(1) - Real(2) * Real(quadrantIndex & 1);

		Real a2 = a * a;
		Real sinMag = coeff4;
		sinMag = sinMag * a2 + coeff3;
		sinMag = sinMag * a2 + coeff2;
		sinMag = sinMag * a2 + coeff1;
		sinMag = a2 * a * sinMag + a;

		Real cosMag = std::sqrt(Real(1) - std::fmin(sinMag * sinMag, Real(1)));

		Real sin = sign * sinMag;
		Real cos = sign * cosMag;

		return { cos, sin };
	}

	void simd(const RealV& inAngle, RealV& outCos, RealV& outSin)
	{
		// Constants.
		const RealV coeff1V(coeff1);
		const RealV coeff2V(coeff2);
		const RealV coeff3V(coeff3);
		const RealV coeff4V(coeff4);

		const RealV piV(Constants::PI);
		const RealV invPiV(Constants::INV_PI);

		const RealV shifterV(shifter);

		RealV shifted = Simd::doNotOptimize(inAngle * invPiV + shifterV);
		RealV quadrantF = Simd::doNotOptimize(shifted - shifterV);
		RealV r = inAngle - quadrantF * piV;

		RealV sign = Simd::as<RealV>(Simd::as<RealIntV>(shifted) << paritySignShift);

		RealV r2 = r * r;
		RealV sinMag = coeff4V;
		sinMag = sinMag * r2 + coeff3V;
		sinMag = sinMag * r2 + coeff2V;
		sinMag = sinMag * r2 + coeff1V;
		sinMag = r2 * r * sinMag + r;

		// TODO: try clamp with min. Because now fused mul-add is impossible.
		RealV cosMag = Simd::sqrt(RealV(1) - Simd::min(sinMag * sinMag, RealV(1)));

		outSin = sign ^ sinMag;
		outCos = sign ^ cosMag;
	}

	void simdInterleaved(const RealV& inAngle, RealV& outA, RealV& outB)
	{
		// Constants.
		const RealV coeff1V(coeff1);
		const RealV coeff2V(coeff2);
		const RealV coeff3V(coeff3);
		const RealV coeff4V(coeff4);

		const RealV piV(Constants::PI);
		const RealV invPiV(Constants::INV_PI);

		const RealV shifterV(shifter);

		RealV shifted = Simd::doNotOptimize(inAngle * invPiV + shifterV);
		RealV quadrantF = Simd::doNotOptimize(shifted - shifterV);
		RealV r = inAngle - quadrantF * piV;

		RealV sign = Simd::as<RealV>(Simd::as<RealIntV>(shifted) << paritySignShift);

		RealV r2 = r * r;
		RealV sinMag = coeff4V;
		sinMag = sinMag * r2 + coeff3V;
		sinMag = sinMag * r2 + coeff2V;
		sinMag = sinMag * r2 + coeff1V;
		sinMag = r2 * r * sinMag + r;

		RealV cosMag = Simd::sqrt(RealV(1) - Simd::min(sinMag * sinMag, RealV(1)));

		RealV sin = sign ^ sinMag;
		RealV cos = sign ^ cosMag;

		Simd::interleave(cos, sin, outA, outB);
	}

	void array(
		const Real* ECSTASY_RESTRICT inAngleArray,
		Real* ECSTASY_RESTRICT outCosArray,
		Real* ECSTASY_RESTRICT outSinArray,
		size_t size
	)
	{
		// Main loop.
		constexpr size_t LANES = RealV::lanes;

		size_t i = 0;
		for (; i + LANES <= size; i += LANES)
		{
			RealV x = Simd::loadu(inAngleArray + i);
			RealV cos, sin;

			simd(x, cos, sin);

			Simd::storeu(outSinArray + i, sin);
			Simd::storeu(outCosArray + i, cos);
		}
		for (; i < size; i++)
		{
			auto [cos, sin] = scalar(inAngleArray[i]);
			outCosArray[i] = cos;
			outSinArray[i] = sin;
		}
	}

	void arrayInterleaved(
		const Real* ECSTASY_RESTRICT inAngleArray,
		Vec2* ECSTASY_RESTRICT outCosSinArray,
		size_t size)
	{
		Real* ECSTASY_RESTRICT outRealArray = (Real*)outCosSinArray;

		// Main loop.
		constexpr size_t LANES = RealV::lanes;

		size_t i = 0;
		for (; i + LANES <= size; i += LANES)
		{
			RealV x = Simd::loadu(inAngleArray + i);
			RealV a, b;

			simdInterleaved(x, a, b);

			Simd::storeu(outRealArray + i * 2 , a);
			Simd::storeu(outRealArray + i * 2 + LANES, b);
		}
		for (; i < size; i++)
		{
			auto [cos, sin] = scalar(inAngleArray[i]);
			outRealArray[i * 2    ] = cos;
			outRealArray[i * 2 + 1] = sin;
		}
	}
}