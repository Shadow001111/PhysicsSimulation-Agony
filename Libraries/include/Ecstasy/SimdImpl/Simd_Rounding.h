#pragma once
#include "SimdReg.h"

namespace Ecstasy::Simd
{
    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> roundToNearest(const Simd<T, Bits>& a) noexcept
        requires IS_REAL<T>
    {
        Simd<T, Bits> s;
        constexpr int MODE = _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC; // Don't raise exceptions on invalid input (e.g. NaN).
        if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_roundscale_ps(a.reg, MODE);
            else if constexpr (Bits == 256) s.reg = _mm256_round_ps(a.reg, MODE);
            else                            s.reg = _mm_round_ps(a.reg, MODE);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_roundscale_pd(a.reg, MODE);
            else if constexpr (Bits == 256) s.reg = _mm256_round_pd(a.reg, MODE);
            else                            s.reg = _mm_round_pd(a.reg, MODE);
        }
        return s;
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> roundTowardsZero(const Simd<T, Bits>& a) noexcept
        requires IS_REAL<T>
    {
        Simd<T, Bits> s;
        constexpr int MODE = _MM_FROUND_TO_ZERO | _MM_FROUND_NO_EXC; // Don't raise exceptions on invalid input (e.g. NaN).
        if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_roundscale_ps(a.reg, MODE);
            else if constexpr (Bits == 256) s.reg = _mm256_round_ps(a.reg, MODE);
            else                            s.reg = _mm_round_ps(a.reg, MODE);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_roundscale_pd(a.reg, MODE);
            else if constexpr (Bits == 256) s.reg = _mm256_round_pd(a.reg, MODE);
            else                            s.reg = _mm_round_pd(a.reg, MODE);
        }
        return s;
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> floor(const Simd<T, Bits>& a) noexcept
        requires IS_REAL<T>
    {
        Simd<T, Bits> s;
        if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_roundscale_ps(a.reg, _MM_FROUND_TO_NEG_INF | _MM_FROUND_NO_EXC);
            else if constexpr (Bits == 256) s.reg = _mm256_floor_ps(a.reg);
            else                            s.reg = _mm_floor_ps(a.reg);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_roundscale_pd(a.reg, _MM_FROUND_TO_NEG_INF | _MM_FROUND_NO_EXC);
            else if constexpr (Bits == 256) s.reg = _mm256_floor_pd(a.reg);
            else                            s.reg = _mm_floor_pd(a.reg);
        }
        return s;
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> ceil(const Simd<T, Bits>& a) noexcept
        requires IS_REAL<T>
    {
        Simd<T, Bits> s;
        if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_roundscale_ps(a.reg, _MM_FROUND_TO_POS_INF | _MM_FROUND_NO_EXC);
            else if constexpr (Bits == 256) s.reg = _mm256_ceil_ps(a.reg);
            else                            s.reg = _mm_ceil_ps(a.reg);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_roundscale_pd(a.reg, _MM_FROUND_TO_POS_INF | _MM_FROUND_NO_EXC);
            else if constexpr (Bits == 256) s.reg = _mm256_ceil_pd(a.reg);
            else                            s.reg = _mm_ceil_pd(a.reg);
        }
        return s;
    }
}
