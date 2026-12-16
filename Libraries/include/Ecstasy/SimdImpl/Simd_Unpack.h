#pragma once
#include "SimdReg.h"
#include "Simd_Permute.h"

namespace Ecstasy::Simd
{
    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> unpackLow(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
    {
        Simd<T, Bits> s;
        if constexpr (IS_32BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_unpacklo_epi32(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_unpacklo_epi32(a.reg, b.reg);
            else                            s.reg = _mm_unpacklo_epi32(a.reg, b.reg);
        }
        else if constexpr (IS_64BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_unpacklo_epi64(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_unpacklo_epi64(a.reg, b.reg);
            else                            s.reg = _mm_unpacklo_epi64(a.reg, b.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_unpacklo_ps(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_unpacklo_ps(a.reg, b.reg);
            else                            s.reg = _mm_unpacklo_ps(a.reg, b.reg);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_unpacklo_pd(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_unpacklo_pd(a.reg, b.reg);
            else                            s.reg = _mm_unpacklo_pd(a.reg, b.reg);
        }
        return s;
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> unpackHigh(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
    {
        Simd<T, Bits> s;
        if constexpr (IS_32BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_unpackhi_epi32(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_unpackhi_epi32(a.reg, b.reg);
            else                            s.reg = _mm_unpackhi_epi32(a.reg, b.reg);
        }
        else if constexpr (IS_64BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_unpackhi_epi64(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_unpackhi_epi64(a.reg, b.reg);
            else                            s.reg = _mm_unpackhi_epi64(a.reg, b.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_unpackhi_ps(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_unpackhi_ps(a.reg, b.reg);
            else                            s.reg = _mm_unpackhi_ps(a.reg, b.reg);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_unpackhi_pd(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_unpackhi_pd(a.reg, b.reg);
            else                            s.reg = _mm_unpackhi_pd(a.reg, b.reg);
        }
        return s;
    }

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
}