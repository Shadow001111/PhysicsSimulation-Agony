#include "MortonCodes.h"

#include "Common/Simd.h"

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace PS_AGONY2D::MortonCodes
{
    using namespace PS_AGONY_COMMON;

    namespace
    {
        template <MortonCode MortonT, typename ValueT>
        inline ValueT part1By1(ValueT x)
        {
            if constexpr (std::same_as<MortonT, uint32_t>)
            {
                x &= ValueT(0x0000ffffu);
                x = (x | (x << 8)) & ValueT(0x00ff00ffu);
                x = (x | (x << 4)) & ValueT(0x0f0f0f0fu);
                x = (x | (x << 2)) & ValueT(0x33333333u);
                x = (x | (x << 1)) & ValueT(0x55555555u);
            }
            else
            {
                x &= ValueT(0x00000000ffffffffull);
                x = (x | (x << 16)) & ValueT(0x0000ffff0000ffffull);
                x = (x | (x << 8)) & ValueT(0x00ff00ff00ff00ffull);
                x = (x | (x << 4)) & ValueT(0x0f0f0f0f0f0f0f0full);
                x = (x | (x << 2)) & ValueT(0x3333333333333333ull);
                x = (x | (x << 1)) & ValueT(0x5555555555555555ull);
            }

            return x;
        }

        template <MortonCode MortonT, typename ValueT>
        inline ValueT morton2D(ValueT x, ValueT y)
        {
            return (part1By1<MortonT>(y) << 1) | part1By1<MortonT>(x);
        }

        template <MortonCode MortonT, Coordinate RealT>
        void encode2DImpl(
            uint32_t count,
            const RealT* ECSTASY_RESTRICT xPtr,
            const RealT* ECSTASY_RESTRICT yPtr,
            MortonT* ECSTASY_RESTRICT mortonCodePtr)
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

                    const MortonV intX = Simd::as<MortonV>(
                        Simd::realToSmallNonNegativeInteger(xV));
                    const MortonV intY = Simd::as<MortonV>(
                        Simd::realToSmallNonNegativeInteger(yV));

                    Simd::store(mortonCodePtr + i, morton2D<MortonT>(intX, intY));
                }
            }
            for (; i < count; i++)
            {
                const SignedT intX = static_cast<SignedT>(xPtr[i]);
                const SignedT intY = static_cast<SignedT>(yPtr[i]);

                mortonCodePtr[i] = morton2D<MortonT>(
                    static_cast<MortonT>(intX),
                    static_cast<MortonT>(intY)
                );
            }
        }
    }

    void u32_float(
        uint32_t count,
        const float* ECSTASY_RESTRICT xPtr,
        const float* ECSTASY_RESTRICT yPtr,
        uint32_t* ECSTASY_RESTRICT mortonCodePtr)
    {
        encode2DImpl<uint32_t>(count, xPtr, yPtr, mortonCodePtr);
    }

    void u32_double(
        uint32_t count,
        const double* ECSTASY_RESTRICT xPtr,
        const double* ECSTASY_RESTRICT yPtr,
        uint32_t* ECSTASY_RESTRICT mortonCodePtr)
    {
        encode2DImpl<uint32_t>(count, xPtr, yPtr, mortonCodePtr);
    }

    void u64_float(
        uint32_t count,
        const float* ECSTASY_RESTRICT xPtr,
        const float* ECSTASY_RESTRICT yPtr,
        uint64_t* ECSTASY_RESTRICT mortonCodePtr)
    {
        encode2DImpl<uint64_t>(count, xPtr, yPtr, mortonCodePtr);
    }

    void u64_double(
        uint32_t count,
        const double* ECSTASY_RESTRICT xPtr,
        const double* ECSTASY_RESTRICT yPtr,
        uint64_t* ECSTASY_RESTRICT mortonCodePtr)
    {
        encode2DImpl<uint64_t>(count, xPtr, yPtr, mortonCodePtr);
    }
}
