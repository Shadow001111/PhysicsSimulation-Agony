#pragma once
#include "SimdReg.h"
#include "Simd_Unpack.h"
#include "Simd_Permute.h"
#include "Simd_ExtractShuffle.h"

namespace Ecstasy::Simd
{
    template<SimdElement T, size_t Bits>
    void interleave(
        const Simd<T, Bits>& a,
        const Simd<T, Bits>& b,
        Simd<T, Bits>& outA,
        Simd<T, Bits>& outB
    ) noexcept
    {
        const auto lo = unpackLow(a, b);
        const auto hi = unpackHigh(a, b);

        if constexpr (Bits == 128)
        {
            outA = lo;
            outB = hi;
        }
        else if constexpr (Bits == 256)
        {
            outA = permute2x128<0, 2>(lo, hi);
            outB = permute2x128<1, 3>(lo, hi);
        }
        else if constexpr (Bits == 512)
        {
            outA = permute2x128<0, 4, 1, 5>(lo, hi);
            outB = permute2x128<2, 6, 3, 7>(lo, hi);
        }
    }

    // TODO: 8-bit and 16-bit deinterleave.
    template<SimdElement T, size_t Bits>
    void deinterleave(
        const Simd<T, Bits>& x,
        const Simd<T, Bits>& y,
        Simd<T, Bits>& outA,
        Simd<T, Bits>& outB
    ) noexcept
        requires (sizeof(T) >= 4)
    {
        Simd<T, Bits> lo;
        Simd<T, Bits> hi;

        if constexpr (Bits == 128)
        {
            lo = x;
            hi = y;
        }
        else if constexpr (Bits == 256)
        {
            lo = permute2x128<0, 2>(x, y);
            hi = permute2x128<1, 3>(x, y);
        }
        else if constexpr (Bits == 512)
        {
            lo = permute2x128<0, 2, 4, 6>(x, y);
            hi = permute2x128<1, 3, 5, 7>(x, y);
        }

        if constexpr (sizeof(T) == 8)
        {
            outA = unpackLow(lo, hi);
            outB = unpackHigh(lo, hi);
        }
        else
        {
            outA = detail::shuffle2<_MM_SHUFFLE(2, 0, 2, 0)>(lo, hi);
            outB = detail::shuffle2<_MM_SHUFFLE(3, 1, 3, 1)>(lo, hi);
        }
    }
}