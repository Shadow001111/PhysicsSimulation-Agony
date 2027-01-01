#pragma once
#include <cstdint>
#include "SimdReg.h"
#include "Simd_Construct.h"

namespace Ecstasy::Simd
{
    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> bitwiseAnd(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
    {
        Simd<T, Bits> s;
        if constexpr (IS_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_and_si512(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_and_si256(a.reg, b.reg);
            else                            s.reg = _mm_and_si128(a.reg, b.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_and_ps(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_and_ps(a.reg, b.reg);
            else                            s.reg = _mm_and_ps(a.reg, b.reg);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_and_pd(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_and_pd(a.reg, b.reg);
            else                            s.reg = _mm_and_pd(a.reg, b.reg);
        }
        return s;
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> bitwiseOr(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
    {
        Simd<T, Bits> s;
        if constexpr (IS_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_or_si512(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_or_si256(a.reg, b.reg);
            else                            s.reg = _mm_or_si128(a.reg, b.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_or_ps(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_or_ps(a.reg, b.reg);
            else                            s.reg = _mm_or_ps(a.reg, b.reg);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_or_pd(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_or_pd(a.reg, b.reg);
            else                            s.reg = _mm_or_pd(a.reg, b.reg);
        }
        return s;
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> bitwiseXor(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
    {
        Simd<T, Bits> s;
        if constexpr (IS_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_xor_si512(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_xor_si256(a.reg, b.reg);
            else                            s.reg = _mm_xor_si128(a.reg, b.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_xor_ps(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_xor_ps(a.reg, b.reg);
            else                            s.reg = _mm_xor_ps(a.reg, b.reg);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_xor_pd(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_xor_pd(a.reg, b.reg);
            else                            s.reg = _mm_xor_pd(a.reg, b.reg);
        }
        return s;
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> bitwiseNot(const Simd<T, Bits>& a) noexcept
    {
        return bitwiseXor(a, fillLanesWithFullValue<T, Bits>());
    }

    // andnot(a, b) = (~a) & b
    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> bitwiseAndnot(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
    {
        Simd<T, Bits> s;
        if constexpr (IS_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_andnot_si512(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_andnot_si256(a.reg, b.reg);
            else                            s.reg = _mm_andnot_si128(a.reg, b.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_andnot_ps(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_andnot_ps(a.reg, b.reg);
            else                            s.reg = _mm_andnot_ps(a.reg, b.reg);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_andnot_pd(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_andnot_pd(a.reg, b.reg);
            else                            s.reg = _mm_andnot_pd(a.reg, b.reg);
        }
        return s;
    }

    // TODO: Emulate 8-bit shifts.
    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> logicalShiftLeft(const Simd<T, Bits>& a, int count) noexcept
        requires (IS_INTEGER<T> && sizeof(T) > 1)
    {
        Simd<T, Bits> s;
        if constexpr (IS_16BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_slli_epi16(a.reg, count);
            else if constexpr (Bits == 256) s.reg = _mm256_slli_epi16(a.reg, count);
            else                            s.reg = _mm_slli_epi16(a.reg, count);
        }
        else if constexpr (IS_32BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_slli_epi32(a.reg, count);
            else if constexpr (Bits == 256) s.reg = _mm256_slli_epi32(a.reg, count);
            else                            s.reg = _mm_slli_epi32(a.reg, count);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_slli_epi64(a.reg, count);
            else if constexpr (Bits == 256) s.reg = _mm256_slli_epi64(a.reg, count);
            else                            s.reg = _mm_slli_epi64(a.reg, count);
        }
        return s;
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> logicalShiftRight(const Simd<T, Bits>& a, int count) noexcept
        requires (IS_INTEGER<T> && sizeof(T) > 1)
    {
        Simd<T, Bits> s;
        if constexpr (IS_16BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_srli_epi16(a.reg, count);
            else if constexpr (Bits == 256) s.reg = _mm256_srli_epi16(a.reg, count);
            else                            s.reg = _mm_srli_epi16(a.reg, count);
        }
        else if constexpr (IS_32BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_srli_epi32(a.reg, count);
            else if constexpr (Bits == 256) s.reg = _mm256_srli_epi32(a.reg, count);
            else                            s.reg = _mm_srli_epi32(a.reg, count);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_srli_epi64(a.reg, count);
            else if constexpr (Bits == 256) s.reg = _mm256_srli_epi64(a.reg, count);
            else                            s.reg = _mm_srli_epi64(a.reg, count);
        }
        return s;
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> arithmeticShiftRight(const Simd<T, Bits>& a, int count) noexcept
        requires (IS_INTEGER<T> && sizeof(T) > 1)
    {
        if constexpr (IS_UNSIGNED_INTEGER<T>)
        {
            // For unsigned, arithmetic right shift is same as logical shift.
            return logicalShiftRight(a, count);
        }
        else if constexpr (IS_I16<T>)
        {
            Simd<T, Bits> s;
            if constexpr (Bits == 512)      s.reg = _mm512_srai_epi16(a.reg, count);
            else if constexpr (Bits == 256) s.reg = _mm256_srai_epi16(a.reg, count);
            else                            s.reg = _mm_srai_epi16(a.reg, count);
            return s;
        }
        else if constexpr (IS_I32<T>)
        {
            Simd<T, Bits> s;
            if constexpr (Bits == 512)      s.reg = _mm512_srai_epi32(a.reg, count);
            else if constexpr (Bits == 256) s.reg = _mm256_srai_epi32(a.reg, count);
            else                            s.reg = _mm_srai_epi32(a.reg, count);
            return s;
        }
        else // int64_t.
        {
            #if defined(ECSTASY_SIMD_AVX512)
            Simd<T, Bits> s;
            if constexpr (Bits == 512)      s.reg = _mm512_srai_epi64(a.reg, count);
            else if constexpr (Bits == 256) s.reg = _mm256_srai_epi64(a.reg, count);
            else                            s.reg = _mm_srai_epi64(a.reg, count);
            return s;
            #else
            // No native 64-bit arithmetic shift: (x >>> n ^ m) - m, where m is the shifted sign bit.
            const Simd<T, Bits> m = logicalShiftRight(fillLanesWith<T, Bits>(INT64_MIN), count);
            const Simd<T, Bits> x = bitwiseXor(logicalShiftRight(a, count), m);
            Simd<T, Bits> s;
            if constexpr (Bits == 256) s.reg = _mm256_sub_epi64(x.reg, m.reg);
            else                       s.reg = _mm_sub_epi64(x.reg, m.reg);
            return s;
            #endif
        }
    }
}
