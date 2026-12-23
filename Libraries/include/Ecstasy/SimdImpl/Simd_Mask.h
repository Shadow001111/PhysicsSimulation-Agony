#pragma once
#include "SimdReg.h"
#include "Simd_Bitwise.h"

namespace Ecstasy::Simd
{
    // Mask to lane-wide register and back (all bits set or cleared per lane).
    // Free on targets without native mask registers.

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> maskToSimd(const SimdMask<T, Bits>& mask) noexcept
    {
        Simd<T, Bits> s;
        #if defined(ECSTASY_SIMD_AVX512)
        if constexpr (IS_32BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_movm_epi32(mask.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_movm_epi32(mask.reg);
            else                            s.reg = _mm_movm_epi32(mask.reg);
        }
        else if constexpr (IS_64BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_movm_epi64(mask.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_movm_epi64(mask.reg);
            else                            s.reg = _mm_movm_epi64(mask.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_castsi512_ps(_mm512_movm_epi32(mask.reg));
            else if constexpr (Bits == 256) s.reg = _mm256_castsi256_ps(_mm256_movm_epi32(mask.reg));
            else                            s.reg = _mm_castsi128_ps(_mm_movm_epi32(mask.reg));
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_castsi512_pd(_mm512_movm_epi64(mask.reg));
            else if constexpr (Bits == 256) s.reg = _mm256_castsi256_pd(_mm256_movm_epi64(mask.reg));
            else                            s.reg = _mm_castsi128_pd(_mm_movm_epi64(mask.reg));
        }
        #else
        s.reg = mask.reg;
        #endif
        return s;
    }

    // Takes the most significant bit of each lane.
    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> simdToMask(const Simd<T, Bits>& a) noexcept
    {
        SimdMask<T, Bits> s;
        #if defined(ECSTASY_SIMD_AVX512)
        if constexpr (IS_32BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_movepi32_mask(a.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_movepi32_mask(a.reg);
            else                            s.reg = _mm_movepi32_mask(a.reg);
        }
        else if constexpr (IS_64BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_movepi64_mask(a.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_movepi64_mask(a.reg);
            else                            s.reg = _mm_movepi64_mask(a.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_movepi32_mask(_mm512_castps_si512(a.reg));
            else if constexpr (Bits == 256) s.reg = _mm256_movepi32_mask(_mm256_castps_si256(a.reg));
            else                            s.reg = _mm_movepi32_mask(_mm_castps_si128(a.reg));
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_movepi64_mask(_mm512_castpd_si512(a.reg));
            else if constexpr (Bits == 256) s.reg = _mm256_movepi64_mask(_mm256_castpd_si256(a.reg));
            else                            s.reg = _mm_movepi64_mask(_mm_castpd_si128(a.reg));
        }
        #else
        s.reg = a.reg;
        #endif
        return s;
    }

    // Mask bitwise operations.

    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> bitwiseAnd(const SimdMask<T, Bits>& a, const SimdMask<T, Bits>& b) noexcept
    {
        #if defined(ECSTASY_SIMD_AVX512)
        SimdMask<T, Bits> s;
        s.reg = static_cast<typename SimdMask<T, Bits>::RegType>(a.reg & b.reg);
        return s;
        #else
        return simdToMask(bitwiseAnd(maskToSimd(a), maskToSimd(b)));
        #endif
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> bitwiseOr(const SimdMask<T, Bits>& a, const SimdMask<T, Bits>& b) noexcept
    {
        #if defined(ECSTASY_SIMD_AVX512)
        SimdMask<T, Bits> s;
        s.reg = static_cast<typename SimdMask<T, Bits>::RegType>(a.reg | b.reg);
        return s;
        #else
        return simdToMask(bitwiseOr(maskToSimd(a), maskToSimd(b)));
        #endif
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> bitwiseXor(const SimdMask<T, Bits>& a, const SimdMask<T, Bits>& b) noexcept
    {
        #if defined(ECSTASY_SIMD_AVX512)
        SimdMask<T, Bits> s;
        s.reg = static_cast<typename SimdMask<T, Bits>::RegType>(a.reg ^ b.reg);
        return s;
        #else
        return simdToMask(bitwiseXor(maskToSimd(a), maskToSimd(b)));
        #endif
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> bitwiseNot(const SimdMask<T, Bits>& a) noexcept
    {
        #if defined(ECSTASY_SIMD_AVX512)
        SimdMask<T, Bits> s;
        s.reg = static_cast<typename SimdMask<T, Bits>::RegType>(a.reg ^ ((1u << SimdMask<T, Bits>::lanes) - 1u));
        return s;
        #else
        return simdToMask(bitwiseNot(maskToSimd(a)));
        #endif
    }

    // andnot(a, b) = (~a) & b
    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> bitwiseAndnot(const SimdMask<T, Bits>& a, const SimdMask<T, Bits>& b) noexcept
    {
        #if defined(ECSTASY_SIMD_AVX512)
        SimdMask<T, Bits> s;
        s.reg = static_cast<typename SimdMask<T, Bits>::RegType>(~a.reg & b.reg);
        return s;
        #else
        return simdToMask(bitwiseAndnot(maskToSimd(a), maskToSimd(b)));
        #endif
    }

    // Movemask. Returns one bit per lane, packed in integer.
    template<SimdElement T, size_t Bits>
    [[nodiscard]] int movemask(const SimdMask<T, Bits>& mask) noexcept
    {
        #if defined(ECSTASY_SIMD_AVX512)
        return static_cast<int>(mask.reg);
        #else
        if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 256) return _mm256_movemask_ps(mask.reg);
            else                       return _mm_movemask_ps(mask.reg);
        }
        else if constexpr (IS_F64<T>)
        {
            if constexpr (Bits == 256) return _mm256_movemask_pd(mask.reg);
            else                       return _mm_movemask_pd(mask.reg);
        }
        else if constexpr (IS_32BIT_INTEGER<T>)
        {
            if constexpr (Bits == 256) return _mm256_movemask_ps(_mm256_castsi256_ps(mask.reg));
            else                       return _mm_movemask_ps(_mm_castsi128_ps(mask.reg));
        }
        else
        {
            if constexpr (Bits == 256) return _mm256_movemask_pd(_mm256_castsi256_pd(mask.reg));
            else                       return _mm_movemask_pd(_mm_castsi128_pd(mask.reg));
        }
        #endif
    }

    // Blend. Value = mask ? b : a.
    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> blendv(const Simd<T, Bits>& a, const Simd<T, Bits>& b, const SimdMask<T, Bits>& mask) noexcept
    {
        Simd<T, Bits> s;
        #if defined(ECSTASY_SIMD_AVX512)
        if constexpr (IS_32BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_mask_blend_epi32(mask.reg, a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_mask_blend_epi32(mask.reg, a.reg, b.reg);
            else                            s.reg = _mm_mask_blend_epi32(mask.reg, a.reg, b.reg);
        }
        else if constexpr (IS_64BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_mask_blend_epi64(mask.reg, a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_mask_blend_epi64(mask.reg, a.reg, b.reg);
            else                            s.reg = _mm_mask_blend_epi64(mask.reg, a.reg, b.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_mask_blend_ps(mask.reg, a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_mask_blend_ps(mask.reg, a.reg, b.reg);
            else                            s.reg = _mm_mask_blend_ps(mask.reg, a.reg, b.reg);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_mask_blend_pd(mask.reg, a.reg, b.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_mask_blend_pd(mask.reg, a.reg, b.reg);
            else                            s.reg = _mm_mask_blend_pd(mask.reg, a.reg, b.reg);
        }
        #else
        if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 256) s.reg = _mm256_blendv_ps(a.reg, b.reg, mask.reg);
            else                       s.reg = _mm_blendv_ps(a.reg, b.reg, mask.reg);
        }
        else if constexpr (IS_F64<T>)
        {
            if constexpr (Bits == 256) s.reg = _mm256_blendv_pd(a.reg, b.reg, mask.reg);
            else                       s.reg = _mm_blendv_pd(a.reg, b.reg, mask.reg);
        }
        else
        {
            if constexpr (Bits == 256) s.reg = _mm256_blendv_epi8(a.reg, b.reg, mask.reg);
            else                       s.reg = _mm_blendv_epi8(a.reg, b.reg, mask.reg);
        }
        #endif
        return s;
    }
}
