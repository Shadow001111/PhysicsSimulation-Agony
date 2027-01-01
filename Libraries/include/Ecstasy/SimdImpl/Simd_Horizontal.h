#pragma once
#include "SimdReg.h"
#include "Simd_Get.h"
#include "Simd_Arithmetic.h"
#include "Simd_MinMaxClamp.h"
#include "Simd_ExtractShuffle.h"

namespace Ecstasy::Simd
{
    // Horizontal operations.

    namespace detail
    {
        template<SimdElement T, typename Op>
        [[nodiscard]] T reduce128ToScalar(const Simd<T, 128>& x, Op op) noexcept
        {
            Simd<T, 128> v = x;
            if constexpr (sizeof(T) == 4)
            {
                v = op(v, shuffle<0xB1>(v));
                v = op(v, shuffle<0x4E>(v));
            }
            else
            {
                v = op(v, shuffle<0x1>(v));
            }
            return getLowest(v);
        }

        template<SimdElement T, size_t Bits, typename Op>
        [[nodiscard]] T horizontalReduce(const Simd<T, Bits>& a, Op op) noexcept
        {
            if constexpr (Bits == 512)
            {
                // Combine two 256 halves, then reduce.
                const Simd<T, 256> v = op(extract256From512<0>(a), extract256From512<1>(a));
                return horizontalReduce(v, op);
            }
            else if constexpr (Bits == 256)
            {
                // Combine two 128 halves, then reduce.
                const Simd<T, 128> v = op(extract128From256<0>(a), extract128From256<1>(a));
                return reduce128ToScalar(v, op);
            }
            else
            {
                return reduce128ToScalar(a, op);
            }
        }
    }

    // TODO: 8-bit and 16-bit horizontal operations.
    template<SimdElement T, size_t Bits>
    [[nodiscard]] T horizontalAdd(const Simd<T, Bits>& a) noexcept
        requires (sizeof(T) >= 4)
    {
        return detail::horizontalReduce(a, [](const auto& x, const auto& y) { return add(x, y); });
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] T horizontalMin(const Simd<T, Bits>& a) noexcept
        requires (sizeof(T) >= 4)
    {
        return detail::horizontalReduce(a, [](const auto& x, const auto& y) { return min(x, y); });
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] T horizontalMax(const Simd<T, Bits>& a) noexcept
        requires (sizeof(T) >= 4)
    {
        return detail::horizontalReduce(a, [](const auto& x, const auto& y) { return max(x, y); });
    }
}
