#include "MortonCodes.h"

#include "Common/Simd.h"

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace PS_AGONY3D::MortonCodes
{
	using namespace PS_AGONY_COMMON;

	namespace
	{
		template <MortonCode MortonT, typename ValueT>
		inline ValueT part1By2(ValueT value)
		{
			if constexpr (std::same_as<MortonT, uint32_t>)
			{
				value &= ValueT(0x000003ffu);
				value = (value | (value << 16)) & ValueT(0x030000ffu);
				value = (value | (value << 8)) & ValueT(0x0300f00fu);
				value = (value | (value << 4)) & ValueT(0x030c30c3u);
				value = (value | (value << 2)) & ValueT(0x09249249u);
			}
			else
			{
				value &= ValueT(0x00000000001fffffull);
				value = (value | (value << 32)) & ValueT(0x001f00000000ffffull);
				value = (value | (value << 16)) & ValueT(0x001f0000ff0000ffull);
				value = (value | (value << 8)) & ValueT(0x100f00f00f00f00full);
				value = (value | (value << 4)) & ValueT(0x10c30c30c30c30c3ull);
				value = (value | (value << 2)) & ValueT(0x1249249249249249ull);
			}

			return value;
		}

		template <MortonCode MortonT, typename ValueT>
		inline ValueT morton3D(ValueT x, ValueT y, ValueT z)
		{
			return
				(part1By2<MortonT>(z) << 2) |
				(part1By2<MortonT>(y) << 1) |
				part1By2<MortonT>(x);
		}

		template <MortonCode MortonT, Coordinate RealT>
		void encode3DImpl(
			uint32_t count,
			const RealT* ECSTASY_RESTRICT xPtr,
			const RealT* ECSTASY_RESTRICT yPtr,
			const RealT* ECSTASY_RESTRICT zPtr,
			MortonT* ECSTASY_RESTRICT mortonCodePtr
		)
		{
			using SignedT = std::conditional_t<
				std::same_as<MortonT, uint32_t>,
				int32_t,
				int64_t
			>;

			using RealV = SimdReg<RealT, Simd::REG_MAX_BYTES * 8>;

			constexpr size_t lanes = RealV::bits / (sizeof(RealT) * 8);

			size_t i = 0;

			if constexpr (sizeof(MortonT) == sizeof(RealT))
			{
				using MortonV = SimdReg<MortonT, Simd::REG_MAX_BYTES * 8>;

				for (; i + lanes <= count; i += lanes)
				{
					const RealV xV = Simd::load<
						typename RealV::ValueType, RealV::bits>(xPtr + i);
					const RealV yV = Simd::load<
						typename RealV::ValueType, RealV::bits>(yPtr + i);
					const RealV zV = Simd::load<
						typename RealV::ValueType, RealV::bits>(zPtr + i);

					const MortonV intX = Simd::as<MortonV>(
						Simd::realToSmallNonNegativeInteger(xV));
					const MortonV intY = Simd::as<MortonV>(
						Simd::realToSmallNonNegativeInteger(yV));
					const MortonV intZ = Simd::as<MortonV>(
						Simd::realToSmallNonNegativeInteger(zV));

					Simd::store(mortonCodePtr + i, morton3D<MortonT>(intX, intY, intZ));
				}
			}
			for (; i < count; i++)
			{
				const SignedT intX = static_cast<SignedT>(xPtr[i]);
				const SignedT intY = static_cast<SignedT>(yPtr[i]);
				const SignedT intZ = static_cast<SignedT>(zPtr[i]);

				mortonCodePtr[i] = morton3D<MortonT>(
					static_cast<MortonT>(intX),
					static_cast<MortonT>(intY),
					static_cast<MortonT>(intZ)
				);
			}
		}
	}

	void u32_float(
		uint32_t count,
		const float* ECSTASY_RESTRICT xPtr,
		const float* ECSTASY_RESTRICT yPtr,
		const float* ECSTASY_RESTRICT zPtr,
		uint32_t* ECSTASY_RESTRICT mortonCodePtr)
	{
		encode3DImpl<uint32_t, float>(count, xPtr, yPtr, zPtr, mortonCodePtr);
	}

	void u32_double(
		uint32_t count,
		const double* ECSTASY_RESTRICT xPtr,
		const double* ECSTASY_RESTRICT yPtr,
		const double* ECSTASY_RESTRICT zPtr,
		uint32_t* ECSTASY_RESTRICT mortonCodePtr)
	{
		encode3DImpl<uint32_t, double>(count, xPtr, yPtr, zPtr, mortonCodePtr);
	}

	void u64_float(
		uint32_t count,
		const float* ECSTASY_RESTRICT xPtr,
		const float* ECSTASY_RESTRICT yPtr,
		const float* ECSTASY_RESTRICT zPtr,
		uint64_t* ECSTASY_RESTRICT mortonCodePtr)
	{
		encode3DImpl<uint64_t, float>(count, xPtr, yPtr, zPtr, mortonCodePtr);
	}

	void u64_double(
		uint32_t count,
		const double* ECSTASY_RESTRICT xPtr,
		const double* ECSTASY_RESTRICT yPtr,
		const double* ECSTASY_RESTRICT zPtr,
		uint64_t* ECSTASY_RESTRICT mortonCodePtr)
	{
		encode3DImpl<uint64_t, double>(count, xPtr, yPtr, zPtr, mortonCodePtr);
	}
}
