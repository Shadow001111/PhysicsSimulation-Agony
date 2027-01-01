#pragma once
#include "SimdReg.h"
#include "Simd_Construct.h"
#include "Simd_Bitwise.h"

namespace Ecstasy::Simd
{
    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> add(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
    {
        Simd<T, Bits> s;
        if constexpr (IS_8BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_add_epi8(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_add_epi8(a.reg, b.reg);
            else                            s.reg = _mm_add_epi8(a.reg, b.reg);
        }
        else if constexpr (IS_16BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_add_epi16(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_add_epi16(a.reg, b.reg);
            else                            s.reg = _mm_add_epi16(a.reg, b.reg);
        }
        else if constexpr (IS_32BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_add_epi32(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_add_epi32(a.reg, b.reg);
            else                            s.reg = _mm_add_epi32(a.reg, b.reg);
        }
        else if constexpr (IS_64BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_add_epi64(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_add_epi64(a.reg, b.reg);
            else                            s.reg = _mm_add_epi64(a.reg, b.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_add_ps(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_add_ps(a.reg, b.reg);
            else                            s.reg = _mm_add_ps(a.reg, b.reg);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_add_pd(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_add_pd(a.reg, b.reg);
            else                            s.reg = _mm_add_pd(a.reg, b.reg);
        }
        return s;
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> sub(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
    {
        Simd<T, Bits> s;
        if constexpr (IS_8BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_sub_epi8(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_sub_epi8(a.reg, b.reg);
            else                            s.reg = _mm_sub_epi8(a.reg, b.reg);
        }
        else if constexpr (IS_16BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_sub_epi16(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_sub_epi16(a.reg, b.reg);
            else                            s.reg = _mm_sub_epi16(a.reg, b.reg);
        }
        else if constexpr (IS_32BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_sub_epi32(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_sub_epi32(a.reg, b.reg);
            else                            s.reg = _mm_sub_epi32(a.reg, b.reg);
        }
        else if constexpr (IS_64BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_sub_epi64(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_sub_epi64(a.reg, b.reg);
            else                            s.reg = _mm_sub_epi64(a.reg, b.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_sub_ps(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_sub_ps(a.reg, b.reg);
            else                            s.reg = _mm_sub_ps(a.reg, b.reg);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_sub_pd(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_sub_pd(a.reg, b.reg);
            else                            s.reg = _mm_sub_pd(a.reg, b.reg);
        }
        return s;
    }

    // TODO: Emulate 32-bit and 64-bit saturated arithmetic.
    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> saturatedAdd(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
        requires (IS_8BIT_INTEGER<T> || IS_16BIT_INTEGER<T>)
    {
        Simd<T, Bits> s;
        if constexpr (IS_I8<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_adds_epi8(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_adds_epi8(a.reg, b.reg);
            else                            s.reg = _mm_adds_epi8(a.reg, b.reg);
        }
        else if constexpr (IS_U8<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_adds_epu8(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_adds_epu8(a.reg, b.reg);
            else                            s.reg = _mm_adds_epu8(a.reg, b.reg);
        }
        else if constexpr (IS_I16<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_adds_epi16(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_adds_epi16(a.reg, b.reg);
            else                            s.reg = _mm_adds_epi16(a.reg, b.reg);
        }
        else if constexpr (IS_U16<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_adds_epu16(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_adds_epu16(a.reg, b.reg);
            else                            s.reg = _mm_adds_epu16(a.reg, b.reg);
        }
        return s;
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> saturatedSub(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
        requires (IS_8BIT_INTEGER<T> || IS_16BIT_INTEGER<T>)
    {
        Simd<T, Bits> s;
        if constexpr (IS_I8<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_subs_epi8(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_subs_epi8(a.reg, b.reg);
            else                            s.reg = _mm_subs_epi8(a.reg, b.reg);
        }
        else if constexpr (IS_U8<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_subs_epu8(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_subs_epu8(a.reg, b.reg);
            else                            s.reg = _mm_subs_epu8(a.reg, b.reg);
        }
        else if constexpr (IS_I16<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_subs_epi16(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_subs_epi16(a.reg, b.reg);
            else                            s.reg = _mm_subs_epi16(a.reg, b.reg);
        }
        else if constexpr (IS_U16<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_subs_epu16(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_subs_epu16(a.reg, b.reg);
            else                            s.reg = _mm_subs_epu16(a.reg, b.reg);
        }
        return s;
    }

    // No 64-bit integer multiply before AVX512.
    // TODO: Emulate 8-bit multiply.
    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> mul(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
        requires (sizeof(T) > 1 && (!IS_64BIT_INTEGER<T> || HAS_AVX512))
    {
        Simd<T, Bits> s;
        if constexpr (IS_16BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_mullo_epi16(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_mullo_epi16(a.reg, b.reg);
            else                            s.reg = _mm_mullo_epi16(a.reg, b.reg);
        }
        else if constexpr (IS_32BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_mullo_epi32(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_mullo_epi32(a.reg, b.reg);
            else                            s.reg = _mm_mullo_epi32(a.reg, b.reg);
        }
        else if constexpr (IS_64BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_mullo_epi64(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_mullo_epi64(a.reg, b.reg);
            else                            s.reg = _mm_mullo_epi64(a.reg, b.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_mul_ps(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_mul_ps(a.reg, b.reg);
            else                            s.reg = _mm_mul_ps(a.reg, b.reg);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_mul_pd(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_mul_pd(a.reg, b.reg);
            else                            s.reg = _mm_mul_pd(a.reg, b.reg);
        }
        return s;
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> div(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
        requires IS_REAL<T>
    {
        Simd<T, Bits> s;
        if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_div_ps(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_div_ps(a.reg, b.reg);
            else                            s.reg = _mm_div_ps(a.reg, b.reg);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_div_pd(a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_div_pd(a.reg, b.reg);
            else                            s.reg = _mm_div_pd(a.reg, b.reg);
        }
        return s;
    }

    // a * b + c
    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> mulAdd(const Simd<T, Bits>& a, const Simd<T, Bits>& b, const Simd<T, Bits>& c) noexcept
        requires IS_REAL<T>
    {
        #if ECSTASY_HAS_FMA
        Simd<T, Bits> s;
        if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_fmadd_ps(a.reg, b.reg, c.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_fmadd_ps(a.reg, b.reg, c.reg);
            else                            s.reg = _mm_fmadd_ps(a.reg, b.reg, c.reg);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_fmadd_pd(a.reg, b.reg, c.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_fmadd_pd(a.reg, b.reg, c.reg);
            else                            s.reg = _mm_fmadd_pd(a.reg, b.reg, c.reg);
        }
        return s;
        #else
        return add(mul(a, b), c);
        #endif
    }

    // a * b - c
    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> mulSub(const Simd<T, Bits>& a, const Simd<T, Bits>& b, const Simd<T, Bits>& c) noexcept
        requires IS_REAL<T>
    {
        #if ECSTASY_HAS_FMA
        Simd<T, Bits> s;
        if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_fmsub_ps(a.reg, b.reg, c.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_fmsub_ps(a.reg, b.reg, c.reg);
            else                            s.reg = _mm_fmsub_ps(a.reg, b.reg, c.reg);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_fmsub_pd(a.reg, b.reg, c.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_fmsub_pd(a.reg, b.reg, c.reg);
            else                            s.reg = _mm_fmsub_pd(a.reg, b.reg, c.reg);
        }
        return s;
        #else
        return sub(mul(a, b), c);
        #endif
    }

    // -(a * b) + c
    // c - a * b
    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> negMulAdd(const Simd<T, Bits>& a, const Simd<T, Bits>& b, const Simd<T, Bits>& c) noexcept
        requires IS_REAL<T>
    {
        #if ECSTASY_HAS_FMA
        Simd<T, Bits> s;
        if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_fnmadd_ps(a.reg, b.reg, c.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_fnmadd_ps(a.reg, b.reg, c.reg);
            else                            s.reg = _mm_fnmadd_ps(a.reg, b.reg, c.reg);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_fnmadd_pd(a.reg, b.reg, c.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_fnmadd_pd(a.reg, b.reg, c.reg);
            else                            s.reg = _mm_fnmadd_pd(a.reg, b.reg, c.reg);
        }
        return s;
        #else
        return sub(c, mul(a, b));
        #endif
    }

    // -(a * b) - c
    // -c - a * b
    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> negMulSub(const Simd<T, Bits>& a, const Simd<T, Bits>& b, const Simd<T, Bits>& c) noexcept
        requires IS_REAL<T>
    {
        #if ECSTASY_HAS_FMA
        Simd<T, Bits> s;
        if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_fnmsub_ps(a.reg, b.reg, c.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_fnmsub_ps(a.reg, b.reg, c.reg);
            else                            s.reg = _mm_fnmsub_ps(a.reg, b.reg, c.reg);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_fnmsub_pd(a.reg, b.reg, c.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_fnmsub_pd(a.reg, b.reg, c.reg);
            else                            s.reg = _mm_fnmsub_pd(a.reg, b.reg, c.reg);
        }
        return s;
        #else
        return sub(sub(fillLanesWithZero<T, Bits>(), c), mul(a, b));
        #endif
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> negate(const Simd<T, Bits>& a) noexcept
    {
        if constexpr (IS_INTEGER<T>)
        {
            return sub(fillLanesWithZero<T, Bits>(), a);
        }
        else
        {
            const Simd<T, Bits> signMask = fillLanesWith<T, Bits>(static_cast<T>(-0.0));
            return bitwiseXor(a, signMask);
        }
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> sqrt(const Simd<T, Bits>& a) noexcept
        requires IS_REAL<T>
    {
        Simd<T, Bits> s;
        if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_sqrt_ps(a.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_sqrt_ps(a.reg);
            else                            s.reg = _mm_sqrt_ps(a.reg);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_sqrt_pd(a.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_sqrt_pd(a.reg);
            else                            s.reg = _mm_sqrt_pd(a.reg);
        }
        return s;
    }

    template<SimdElement T, size_t Bits = REG_WIDTH_FOR<T>>
    [[nodiscard]] Simd<T, Bits> getAbsMask() noexcept
        requires IS_REAL<T>
    {
        Simd<T, Bits> s;
        if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_castsi512_ps(_mm512_set1_epi32(0x7FFFFFFF));
            else if constexpr (Bits == 256) s.reg = _mm256_castsi256_ps(_mm256_set1_epi32(0x7FFFFFFF));
            else                            s.reg = _mm_castsi128_ps(_mm_set1_epi32(0x7FFFFFFF));
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_castsi512_pd(_mm512_set1_epi64(0x7FFFFFFFFFFFFFFFll));
            else if constexpr (Bits == 256) s.reg = _mm256_castsi256_pd(_mm256_set1_epi64x(0x7FFFFFFFFFFFFFFFll));
            else                            s.reg = _mm_castsi128_pd(_mm_set1_epi64x(0x7FFFFFFFFFFFFFFFll));
        }
        return s;
    }

    template<SimdType Target>
    [[nodiscard]] Target getAbsMask() noexcept
        requires IS_REAL<typename Target::ValueType>
    {
        return getAbsMask<typename Target::ValueType, Target::bits>();
    }

    // TODO: Emulate 64-bit integer abs without AVX512.
    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> abs(const Simd<T, Bits>& a) noexcept
        requires (!IS_UNSIGNED_INTEGER<T> && (!IS_I64<T> || HAS_AVX512))
    {
        if constexpr (IS_REAL<T>)
        {
            return bitwiseAnd(a, getAbsMask<T, Bits>());
        }
        else
        {
            Simd<T, Bits> s;
            if constexpr (IS_I8<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_abs_epi8(a.reg);
                else if constexpr (Bits == 256) s.reg = _mm256_abs_epi8(a.reg);
                else                            s.reg = _mm_abs_epi8(a.reg);
            }
            else if constexpr (IS_I16<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_abs_epi16(a.reg);
                else if constexpr (Bits == 256) s.reg = _mm256_abs_epi16(a.reg);
                else                            s.reg = _mm_abs_epi16(a.reg);
            }
            else if constexpr (IS_I32<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_abs_epi32(a.reg);
                else if constexpr (Bits == 256) s.reg = _mm256_abs_epi32(a.reg);
                else                            s.reg = _mm_abs_epi32(a.reg);
            }
            else
            {
                if constexpr (Bits == 512)      s.reg = _mm512_abs_epi64(a.reg);
                else if constexpr (Bits == 256) s.reg = _mm256_abs_epi64(a.reg);
                else                            s.reg = _mm_abs_epi64(a.reg);
            }
            return s;
        }
    }
}
