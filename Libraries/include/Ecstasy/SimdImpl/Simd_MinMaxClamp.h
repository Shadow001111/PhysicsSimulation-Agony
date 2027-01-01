#pragma once
#include "SimdReg.h"
#include "Simd_Mask.h"
#include "Simd_Compare.h"

namespace Ecstasy::Simd
{
    // 64-bit integers have native instructions only on AVX512, emulated otherwise.
    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> min(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
    {
        Simd<T, Bits> s;
        if constexpr (IS_I8<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_min_epi8(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_min_epi8(a.reg, b.reg);
            else                            s.reg = _mm_min_epi8(a.reg, b.reg);
        }
        else if constexpr (IS_U8<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_min_epu8(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_min_epu8(a.reg, b.reg);
            else                            s.reg = _mm_min_epu8(a.reg, b.reg);
        }
        else if constexpr (IS_I16<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_min_epi16(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_min_epi16(a.reg, b.reg);
            else                            s.reg = _mm_min_epi16(a.reg, b.reg);
        }
        else if constexpr (IS_U16<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_min_epu16(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_min_epu16(a.reg, b.reg);
            else                            s.reg = _mm_min_epu16(a.reg, b.reg);
        }
        else if constexpr (IS_I32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_min_epi32(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_min_epi32(a.reg, b.reg);
            else                            s.reg = _mm_min_epi32(a.reg, b.reg);
        }
        else if constexpr (IS_U32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_min_epu32(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_min_epu32(a.reg, b.reg);
            else                            s.reg = _mm_min_epu32(a.reg, b.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_min_ps(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_min_ps(a.reg, b.reg);
            else                            s.reg = _mm_min_ps(a.reg, b.reg);
        }
        else if constexpr (IS_F64<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_min_pd(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_min_pd(a.reg, b.reg);
            else                            s.reg = _mm_min_pd(a.reg, b.reg);
        }
        else
        {
            #if defined(ECSTASY_SIMD_AVX512)
            if constexpr (IS_I64<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_min_epi64(a.reg, b.reg);
                else if constexpr (Bits == 256) s.reg = _mm256_min_epi64(a.reg, b.reg);
                else                            s.reg = _mm_min_epi64(a.reg, b.reg);
            }
            else
            {
                if constexpr (Bits == 512)      s.reg = _mm512_min_epu64(a.reg, b.reg);
                else if constexpr (Bits == 256) s.reg = _mm256_min_epu64(a.reg, b.reg);
                else                            s.reg = _mm_min_epu64(a.reg, b.reg);
            }
            #else
            return blendv(b, a, compareLess(a, b));
            #endif
        }
        return s;
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> max(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
    {
        Simd<T, Bits> s;
        if constexpr (IS_I8<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_max_epi8(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_max_epi8(a.reg, b.reg);
            else                            s.reg = _mm_max_epi8(a.reg, b.reg);
        }
        else if constexpr (IS_U8<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_max_epu8(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_max_epu8(a.reg, b.reg);
            else                            s.reg = _mm_max_epu8(a.reg, b.reg);
        }
        else if constexpr (IS_I16<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_max_epi16(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_max_epi16(a.reg, b.reg);
            else                            s.reg = _mm_max_epi16(a.reg, b.reg);
        }
        else if constexpr (IS_U16<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_max_epu16(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_max_epu16(a.reg, b.reg);
            else                            s.reg = _mm_max_epu16(a.reg, b.reg);
        }
        else if constexpr (IS_I32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_max_epi32(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_max_epi32(a.reg, b.reg);
            else                            s.reg = _mm_max_epi32(a.reg, b.reg);
        }
        else if constexpr (IS_U32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_max_epu32(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_max_epu32(a.reg, b.reg);
            else                            s.reg = _mm_max_epu32(a.reg, b.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_max_ps(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_max_ps(a.reg, b.reg);
            else                            s.reg = _mm_max_ps(a.reg, b.reg);
        }
        else if constexpr (IS_F64<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_max_pd(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_max_pd(a.reg, b.reg);
            else                            s.reg = _mm_max_pd(a.reg, b.reg);
        }
        else
        {
            #if defined(ECSTASY_SIMD_AVX512)
            if constexpr (IS_I64<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_max_epi64(a.reg, b.reg);
                else if constexpr (Bits == 256) s.reg = _mm256_max_epi64(a.reg, b.reg);
                else                            s.reg = _mm_max_epi64(a.reg, b.reg);
            }
            else
            {
                if constexpr (Bits == 512)      s.reg = _mm512_max_epu64(a.reg, b.reg);
                else if constexpr (Bits == 256) s.reg = _mm256_max_epu64(a.reg, b.reg);
                else                            s.reg = _mm_max_epu64(a.reg, b.reg);
            }
            #else
            return blendv(b, a, compareGreater(a, b));
            #endif
        }
        return s;
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> clamp(const Simd<T, Bits>& value, const Simd<T, Bits>& minBoundary, const Simd<T, Bits>& maxBoundary) noexcept
    {
        return min(maxBoundary, max(minBoundary, value));
    }
}
