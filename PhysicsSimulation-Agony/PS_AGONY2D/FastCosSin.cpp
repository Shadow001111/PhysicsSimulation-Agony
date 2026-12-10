#include "FastCosSin.h"
#include "Constants.h"

#include <cmath>

namespace PS_AGONY2D::FastCosSin
{
	namespace
	{
		constexpr Real coeff1 = -0.16666660917225948f;
		constexpr Real coeff2 = 0.0083330598295938887f;
		constexpr Real coeff3 = -0.000198071543858497f;
		constexpr Real coeff4 = 2.5977184259406059e-06f;

		constexpr int signMaskShift = sizeof(Real) * 8 - 2;

		constexpr int quadrantSignShift = sizeof(Real) * 8 - 2;
		constexpr int paritySignShift = sizeof(Real) * 8 - 1;

		constexpr Real shifter = sizeof(Real) == 4 ? 12582912.0f : 6755399441055744.0;

		using IntSimd = std::conditional_t<sizeof(Real) == 8,
			Ecstasy::Core::Simd<int64_t>,
			Ecstasy::Core::Simd<int32_t>>;
	}

	// Functions.

	void simd(const RealSimd& inAngle, RealSimd& outCos, RealSimd& outSin)
	{
		// Constants.
		const RealSimd coeff1V(coeff1);
		const RealSimd coeff2V(coeff2);
		const RealSimd coeff3V(coeff3);
		const RealSimd coeff4V(coeff4);

		const RealSimd piV(Constants::PI);
		const RealSimd invPiV(Constants::INV_PI);
		//const RealSimd halfPiV(Constants::HALF_PI);
		//const RealSimd invHalfPiV(Constants::INV_HALF_PI);

		const RealSimd shifterV(shifter);

		RealSimd shifted = (inAngle * invPiV + shifterV).doNotOptimize();
		RealSimd quadrantF = (shifted - shifterV).doNotOptimize();
		RealSimd r = inAngle - quadrantF * piV;

		RealSimd sign = (shifted.as<IntSimd>() << paritySignShift).as<RealSimd>();

		RealSimd r2 = r * r;
		RealSimd sinMag = coeff4V;
		sinMag = sinMag * r2 + coeff3V;
		sinMag = sinMag * r2 + coeff2V;
		sinMag = sinMag * r2 + coeff1V;
		sinMag = r2 * r * sinMag + r;

		// TODO: try clamp with min. Because now fused mul-add is impossible.
		RealSimd cosMag = RealSimd::sqrt(RealSimd(1) - RealSimd::min(sinMag * sinMag, RealSimd(1)));

		outSin = sign ^ sinMag;
		outCos = sign ^ cosMag;
	}

	std::pair<Real, Real> single(const Real angle)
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

	void array(
		const Real* ECSTASY_RESTRICT inAngleArray,
		Real* ECSTASY_RESTRICT outCosArray,
		Real* ECSTASY_RESTRICT outSinArray,
		size_t size
	)
	{
		// Main loop.
		constexpr size_t LANES = RealSimd::lanes;

		size_t i = 0;
		for (; i + LANES <= size; i += LANES)
		{
			RealSimd x = RealSimd::loadu(inAngleArray + i);
			RealSimd cos, sin;

			simd(x, cos, sin);

			sin.storeu(outSinArray + i);
			cos.storeu(outCosArray + i);
		}
		for (; i < size; i++)
		{
			auto [cos, sin] = single(inAngleArray[i]);
			outSinArray[i] = sin;
			outCosArray[i] = cos;
		}
	}
}