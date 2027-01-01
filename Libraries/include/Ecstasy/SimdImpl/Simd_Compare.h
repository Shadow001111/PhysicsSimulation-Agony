#pragma once
#include "SimdReg.h"
#include "Simd_Construct.h"
#include "Simd_Bitwise.h"
#include "Simd_Mask.h"

namespace Ecstasy::Simd
{
    // Comparisons return a lane mask.

    #if defined(ECSTASY_SIMD_AVX512)
    namespace detail
    {
        // Floating-point types use _CMP_* predicates, integer types use _MM_CMPINT_* predicates.
        template<int RealPredicate, int IntPredicate, SimdElement T, size_t Bits>
        [[nodiscard]] SimdMask<T, Bits> compareAvx512(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
        {
            SimdMask<T, Bits> s;
            if constexpr (IS_F32<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_cmp_ps_mask(a.reg, b.reg, RealPredicate);
                else if constexpr (Bits == 256) s.reg = _mm256_cmp_ps_mask(a.reg, b.reg, RealPredicate);
                else                            s.reg = _mm_cmp_ps_mask(a.reg, b.reg, RealPredicate);
            }
            else if constexpr (IS_F64<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_cmp_pd_mask(a.reg, b.reg, RealPredicate);
                else if constexpr (Bits == 256) s.reg = _mm256_cmp_pd_mask(a.reg, b.reg, RealPredicate);
                else                            s.reg = _mm_cmp_pd_mask(a.reg, b.reg, RealPredicate);
            }
            else if constexpr (IS_I8<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_cmp_epi8_mask(a.reg, b.reg, IntPredicate);
                else if constexpr (Bits == 256) s.reg = _mm256_cmp_epi8_mask(a.reg, b.reg, IntPredicate);
                else                            s.reg = _mm_cmp_epi8_mask(a.reg, b.reg, IntPredicate);
            }
            else if constexpr (IS_U8<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_cmp_epu8_mask(a.reg, b.reg, IntPredicate);
                else if constexpr (Bits == 256) s.reg = _mm256_cmp_epu8_mask(a.reg, b.reg, IntPredicate);
                else                            s.reg = _mm_cmp_epu8_mask(a.reg, b.reg, IntPredicate);
            }
            else if constexpr (IS_I16<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_cmp_epi16_mask(a.reg, b.reg, IntPredicate);
                else if constexpr (Bits == 256) s.reg = _mm256_cmp_epi16_mask(a.reg, b.reg, IntPredicate);
                else                            s.reg = _mm_cmp_epi16_mask(a.reg, b.reg, IntPredicate);
            }
            else if constexpr (IS_U16<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_cmp_epu16_mask(a.reg, b.reg, IntPredicate);
                else if constexpr (Bits == 256) s.reg = _mm256_cmp_epu16_mask(a.reg, b.reg, IntPredicate);
                else                            s.reg = _mm_cmp_epu16_mask(a.reg, b.reg, IntPredicate);
            }
            else if constexpr (IS_I32<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_cmp_epi32_mask(a.reg, b.reg, IntPredicate);
                else if constexpr (Bits == 256) s.reg = _mm256_cmp_epi32_mask(a.reg, b.reg, IntPredicate);
                else                            s.reg = _mm_cmp_epi32_mask(a.reg, b.reg, IntPredicate);
            }
            else if constexpr (IS_U32<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_cmp_epu32_mask(a.reg, b.reg, IntPredicate);
                else if constexpr (Bits == 256) s.reg = _mm256_cmp_epu32_mask(a.reg, b.reg, IntPredicate);
                else                            s.reg = _mm_cmp_epu32_mask(a.reg, b.reg, IntPredicate);
            }
            else if constexpr (IS_I64<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_cmp_epi64_mask(a.reg, b.reg, IntPredicate);
                else if constexpr (Bits == 256) s.reg = _mm256_cmp_epi64_mask(a.reg, b.reg, IntPredicate);
                else                            s.reg = _mm_cmp_epi64_mask(a.reg, b.reg, IntPredicate);
            }
            else
            {
                if constexpr (Bits == 512)      s.reg = _mm512_cmp_epu64_mask(a.reg, b.reg, IntPredicate);
                else if constexpr (Bits == 256) s.reg = _mm256_cmp_epu64_mask(a.reg, b.reg, IntPredicate);
                else                            s.reg = _mm_cmp_epu64_mask(a.reg, b.reg, IntPredicate);
            }
            return s;
        }
    }
    #endif

    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> compareEqual(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
    {
        #if defined(ECSTASY_SIMD_AVX512)
        return detail::compareAvx512<_CMP_EQ_OQ, _MM_CMPINT_EQ>(a, b);
        #else
        SimdMask<T, Bits> s;
        if constexpr (IS_8BIT_INTEGER<T>)
        {
            if constexpr (Bits == 256) s.reg = _mm256_cmpeq_epi8(a.reg, b.reg);
            else                       s.reg = _mm_cmpeq_epi8(a.reg, b.reg);
        }
        else if constexpr (IS_16BIT_INTEGER<T>)
        {
            if constexpr (Bits == 256) s.reg = _mm256_cmpeq_epi16(a.reg, b.reg);
            else                       s.reg = _mm_cmpeq_epi16(a.reg, b.reg);
        }
        else if constexpr (IS_32BIT_INTEGER<T>)
        {
            if constexpr (Bits == 256) s.reg = _mm256_cmpeq_epi32(a.reg, b.reg);
            else                       s.reg = _mm_cmpeq_epi32(a.reg, b.reg);
        }
        else if constexpr (IS_64BIT_INTEGER<T>)
        {
            if constexpr (Bits == 256) s.reg = _mm256_cmpeq_epi64(a.reg, b.reg);
            else                       s.reg = _mm_cmpeq_epi64(a.reg, b.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 256) s.reg = _mm256_cmp_ps(a.reg, b.reg, _CMP_EQ_OQ);
            else                       s.reg = _mm_cmpeq_ps(a.reg, b.reg);
        }
        else
        {
            if constexpr (Bits == 256) s.reg = _mm256_cmp_pd(a.reg, b.reg, _CMP_EQ_OQ);
            else                       s.reg = _mm_cmpeq_pd(a.reg, b.reg);
        }
        return s;
        #endif
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> compareNotEqual(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
    {
        #if defined(ECSTASY_SIMD_AVX512)
        return detail::compareAvx512<_CMP_NEQ_UQ, _MM_CMPINT_NE>(a, b);
        #else
        if constexpr (IS_INTEGER<T>)
        {
            return bitwiseNot(compareEqual(a, b));
        }
        else
        {
            SimdMask<T, Bits> s;
            if constexpr (IS_F32<T>)
            {
                if constexpr (Bits == 256) s.reg = _mm256_cmp_ps(a.reg, b.reg, _CMP_NEQ_UQ);
                else                       s.reg = _mm_cmpneq_ps(a.reg, b.reg);
            }
            else
            {
                if constexpr (Bits == 256) s.reg = _mm256_cmp_pd(a.reg, b.reg, _CMP_NEQ_UQ);
                else                       s.reg = _mm_cmpneq_pd(a.reg, b.reg);
            }
            return s;
        }
        #endif
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> compareLess(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
    {
        #if defined(ECSTASY_SIMD_AVX512)
        return detail::compareAvx512<_CMP_LT_OQ, _MM_CMPINT_LT>(a, b);
        #else
        SimdMask<T, Bits> s;
        if constexpr (IS_UNSIGNED_INTEGER<T>)
        {
            // a < b  ->  (a ^ signBit) < (b ^ signBit) as signed.
            constexpr T signBit = static_cast<T>(T(1) << (sizeof(T) * 8 - 1));
            const Simd<T, Bits> aXor = bitwiseXor(a, fillLanesWith<T, Bits>(signBit));
            const Simd<T, Bits> bXor = bitwiseXor(b, fillLanesWith<T, Bits>(signBit));
            if constexpr (IS_8BIT_INTEGER<T>)
            {
                if constexpr (Bits == 256) s.reg = _mm256_cmpgt_epi8(bXor.reg, aXor.reg);
                else                       s.reg = _mm_cmpgt_epi8(bXor.reg, aXor.reg);
            }
            else if constexpr (IS_16BIT_INTEGER<T>)
            {
                if constexpr (Bits == 256) s.reg = _mm256_cmpgt_epi16(bXor.reg, aXor.reg);
                else                       s.reg = _mm_cmpgt_epi16(bXor.reg, aXor.reg);
            }
            else if constexpr (IS_32BIT_INTEGER<T>)
            {
                if constexpr (Bits == 256) s.reg = _mm256_cmpgt_epi32(bXor.reg, aXor.reg);
                else                       s.reg = _mm_cmpgt_epi32(bXor.reg, aXor.reg);
            }
            else
            {
                if constexpr (Bits == 256) s.reg = _mm256_cmpgt_epi64(bXor.reg, aXor.reg);
                else                       s.reg = _mm_cmpgt_epi64(bXor.reg, aXor.reg);
            }
        }
        else if constexpr (IS_I8<T>)
        {
            if constexpr (Bits == 256) s.reg = _mm256_cmpgt_epi8(b.reg, a.reg);
            else                       s.reg = _mm_cmpgt_epi8(b.reg, a.reg);
        }
        else if constexpr (IS_I16<T>)
        {
            if constexpr (Bits == 256) s.reg = _mm256_cmpgt_epi16(b.reg, a.reg);
            else                       s.reg = _mm_cmpgt_epi16(b.reg, a.reg);
        }
        else if constexpr (IS_I32<T>)
        {
            if constexpr (Bits == 256) s.reg = _mm256_cmpgt_epi32(b.reg, a.reg);
            else                       s.reg = _mm_cmpgt_epi32(b.reg, a.reg);
        }
        else if constexpr (IS_I64<T>)
        {
            if constexpr (Bits == 256) s.reg = _mm256_cmpgt_epi64(b.reg, a.reg);
            else                       s.reg = _mm_cmpgt_epi64(b.reg, a.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 256) s.reg = _mm256_cmp_ps(a.reg, b.reg, _CMP_LT_OQ);
            else                       s.reg = _mm_cmplt_ps(a.reg, b.reg);
        }
        else
        {
            if constexpr (Bits == 256) s.reg = _mm256_cmp_pd(a.reg, b.reg, _CMP_LT_OQ);
            else                       s.reg = _mm_cmplt_pd(a.reg, b.reg);
        }
        return s;
        #endif
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> compareGreater(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
    {
        #if defined(ECSTASY_SIMD_AVX512)
        return detail::compareAvx512<_CMP_GT_OQ, _MM_CMPINT_NLE>(a, b);
        #else
        return compareLess(b, a);
        #endif
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> compareLessEqual(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
    {
        #if defined(ECSTASY_SIMD_AVX512)
        return detail::compareAvx512<_CMP_LE_OQ, _MM_CMPINT_LE>(a, b);
        #else
        if constexpr (IS_INTEGER<T>)
        {
            return bitwiseNot(compareGreater(a, b));
        }
        else
        {
            SimdMask<T, Bits> s;
            if constexpr (IS_F32<T>)
            {
                if constexpr (Bits == 256) s.reg = _mm256_cmp_ps(a.reg, b.reg, _CMP_LE_OQ);
                else                       s.reg = _mm_cmple_ps(a.reg, b.reg);
            }
            else
            {
                if constexpr (Bits == 256) s.reg = _mm256_cmp_pd(a.reg, b.reg, _CMP_LE_OQ);
                else                       s.reg = _mm_cmple_pd(a.reg, b.reg);
            }
            return s;
        }
        #endif
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> compareGreaterEqual(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
    {
        #if defined(ECSTASY_SIMD_AVX512)
        return detail::compareAvx512<_CMP_GE_OQ, _MM_CMPINT_NLT>(a, b);
        #else
        if constexpr (IS_INTEGER<T>)
        {
            return bitwiseNot(compareLess(a, b));
        }
        else
        {
            SimdMask<T, Bits> s;
            if constexpr (IS_F32<T>)
            {
                if constexpr (Bits == 256) s.reg = _mm256_cmp_ps(a.reg, b.reg, _CMP_GE_OQ);
                else                       s.reg = _mm_cmpge_ps(a.reg, b.reg);
            }
            else
            {
                if constexpr (Bits == 256) s.reg = _mm256_cmp_pd(a.reg, b.reg, _CMP_GE_OQ);
                else                       s.reg = _mm_cmpge_pd(a.reg, b.reg);
            }
            return s;
        }
        #endif
    }
}
