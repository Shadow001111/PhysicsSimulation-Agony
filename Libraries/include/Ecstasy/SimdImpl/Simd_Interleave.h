#pragma once
#include "SimdReg.h"

namespace Ecstasy::Simd
{
    // Interleave two vectors into two vectors.
    template<SimdElement T, size_t Bits>
    [[nodiscard]] void interleave(
        const Simd<T, Bits>& inA, const Simd<T, Bits>& inB,
        Simd<T, Bits>& outA, Simd<T, Bits>& outB
    ) noexcept
    {
        Simd<T, Bits> lo;
        Simd<T, Bits> hi;

        if constexpr (IS_32BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)
            {
                lo.reg = _mm512_unpacklo_epi32(inA.reg, inB.reg);
                hi.reg = _mm512_unpackhi_epi32(inA.reg, inB.reg);
            }
            else if constexpr (Bits == 256)
            {
                lo.reg = _mm256_unpacklo_epi32(inA.reg, inB.reg);
                hi.reg = _mm256_unpackhi_epi32(inA.reg, inB.reg);
            }
            else
            {
                lo.reg = _mm_unpacklo_epi32(inA.reg, inB.reg);
                hi.reg = _mm_unpackhi_epi32(inA.reg, inB.reg);
            }
        }
        else if constexpr (IS_64BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)
            {
                lo.reg = _mm512_unpacklo_epi64(inA.reg, inB.reg);
                hi.reg = _mm512_unpackhi_epi64(inA.reg, inB.reg);
            }
            else if constexpr (Bits == 256)
            {
                lo.reg = _mm256_unpacklo_epi64(inA.reg, inB.reg);
                hi.reg = _mm256_unpackhi_epi64(inA.reg, inB.reg);
            }
            else
            {
                lo.reg = _mm_unpacklo_epi64(inA.reg, inB.reg);
                hi.reg = _mm_unpackhi_epi64(inA.reg, inB.reg);
            }
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)
            {
                lo.reg = _mm512_unpacklo_ps(inA.reg, inB.reg);
                hi.reg = _mm512_unpackhi_ps(inA.reg, inB.reg);
            }
            else if constexpr (Bits == 256)
            {
                lo.reg = _mm256_unpacklo_ps(inA.reg, inB.reg);
                hi.reg = _mm256_unpackhi_ps(inA.reg, inB.reg);
            }
            else
            {
                lo.reg = _mm_unpacklo_ps(inA.reg, inB.reg);
                hi.reg = _mm_unpackhi_ps(inA.reg, inB.reg);
            }
        }
        else
        {
            if constexpr (Bits == 512)
            {
                lo.reg = _mm512_unpacklo_pd(inA.reg, inB.reg);
                hi.reg = _mm512_unpackhi_pd(inA.reg, inB.reg);
            }
            else if constexpr (Bits == 256)
            {
                lo.reg = _mm256_unpacklo_pd(inA.reg, inB.reg);
                hi.reg = _mm256_unpackhi_pd(inA.reg, inB.reg);
            }
            else
            {
                lo.reg = _mm_unpacklo_pd(inA.reg, inB.reg);
                hi.reg = _mm_unpackhi_pd(inA.reg, inB.reg);
            }
        }

        outA = lo;
        outB = hi;
    }
}