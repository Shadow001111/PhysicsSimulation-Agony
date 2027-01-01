#pragma once
#include "SimdReg.h"
#include "Simd_Reinterpret.h"

namespace Ecstasy::Simd
{
    template<SimdElement T, size_t Bits>
    [[nodiscard]] T getLowest(const Simd<T, Bits>& a) noexcept
    {
        if constexpr (Bits == 512)
        {
            return getLowest(castFrom512to128(a));
        }
        else if constexpr (IS_INTEGER<T> && sizeof(T) <= 4)
        {
            if constexpr (Bits == 256) return static_cast<T>(_mm256_cvtsi256_si32(a.reg));
            else                       return static_cast<T>(_mm_cvtsi128_si32(a.reg));
        }
        else if constexpr (IS_64BIT_INTEGER<T>)
        {
            if constexpr (Bits == 256) return static_cast<T>(_mm_cvtsi128_si64(_mm256_castsi256_si128(a.reg)));
            else                       return static_cast<T>(_mm_cvtsi128_si64(a.reg));
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 256) return _mm256_cvtss_f32(a.reg);
            else                       return _mm_cvtss_f32(a.reg);
        }
        else
        {
            if constexpr (Bits == 256) return _mm256_cvtsd_f64(a.reg);
            else                       return _mm_cvtsd_f64(a.reg);
        }
    }
}
