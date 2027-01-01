#pragma once
#include "SimdReg.h"

namespace Ecstasy::Simd
{
    template<SimdElement T, size_t Bits = REG_WIDTH_FOR<T>>
    [[nodiscard]] Simd<T, Bits> fillLanesWith(const T& val) noexcept
    {
        return Simd<T, Bits>(val);
    }

    template<SimdType Target>
    [[nodiscard]] Target fillLanesWith(const typename Target::ValueType& val) noexcept
    {
        return fillLanesWith<typename Target::ValueType, Target::bits>(val);
    }

    template<SimdElement T, size_t Bits = REG_WIDTH_FOR<T>>
    [[nodiscard]] Simd<T, Bits> fillLanesWithZero() noexcept
    {
        Simd<T, Bits> s;
        if constexpr (IS_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_setzero_si512();
            else if constexpr (Bits == 256) s.reg = _mm256_setzero_si256();
            else                            s.reg = _mm_setzero_si128();
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_setzero_ps();
            else if constexpr (Bits == 256) s.reg = _mm256_setzero_ps();
            else                            s.reg = _mm_setzero_ps();
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_setzero_pd();
            else if constexpr (Bits == 256) s.reg = _mm256_setzero_pd();
            else                            s.reg = _mm_setzero_pd();
        }
        return s;
    }

    template<SimdType Target>
    [[nodiscard]] Target fillLanesWithZero() noexcept
    {
        return fillLanesWithZero<typename Target::ValueType, Target::bits>();
    }

    template<SimdElement T, size_t Bits = REG_WIDTH_FOR<T>>
    [[nodiscard]] Simd<T, Bits> fillLanesWithFullValue() noexcept
    {
        if constexpr (IS_INTEGER<T>)
        {
            return fillLanesWith<T, Bits>(static_cast<T>(-1));
        }
        else
        {
            Simd<T, Bits> s;
            if constexpr (IS_F32<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_castsi512_ps(_mm512_set1_epi32(-1));
                else if constexpr (Bits == 256) s.reg = _mm256_castsi256_ps(_mm256_set1_epi32(-1));
                else                            s.reg = _mm_castsi128_ps(_mm_set1_epi32(-1));
            }
            else
            {
                if constexpr (Bits == 512)      s.reg = _mm512_castsi512_pd(_mm512_set1_epi64(-1));
                else if constexpr (Bits == 256) s.reg = _mm256_castsi256_pd(_mm256_set1_epi64x(-1));
                else                            s.reg = _mm_castsi128_pd(_mm_set1_epi64x(-1));
            }
            return s;
        }
    }

    template<SimdType Target>
    [[nodiscard]] Target fillLanesWithFullValue() noexcept
    {
        return fillLanesWithFullValue<typename Target::ValueType, Target::bits>();
    }

    // Loads in reverse order (first argument becomes highest lane).
    template<SimdElement T, size_t Bits = REG_WIDTH_FOR<T>, typename... Args>
    [[nodiscard]] Simd<T, Bits> set(Args... vals) noexcept
    {
        static_assert(sizeof...(vals) == Simd<T, Bits>::lanes);
        static_assert((std::is_convertible_v<Args, T> && ...));

        Simd<T, Bits> s;
        if constexpr (IS_8BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_set_epi8(static_cast<char>(vals)...);
            else if constexpr (Bits == 256) s.reg = _mm256_set_epi8(static_cast<char>(vals)...);
            else                            s.reg = _mm_set_epi8(static_cast<char>(vals)...);
        }
        else if constexpr (IS_16BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_set_epi16(static_cast<short>(vals)...);
            else if constexpr (Bits == 256) s.reg = _mm256_set_epi16(static_cast<short>(vals)...);
            else                            s.reg = _mm_set_epi16(static_cast<short>(vals)...);
        }
        else if constexpr (IS_32BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_set_epi32(static_cast<int32_t>(vals)...);
            else if constexpr (Bits == 256) s.reg = _mm256_set_epi32(static_cast<int32_t>(vals)...);
            else                            s.reg = _mm_set_epi32(static_cast<int32_t>(vals)...);
        }
        else if constexpr (IS_64BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_set_epi64(static_cast<int64_t>(vals)...);
            else if constexpr (Bits == 256) s.reg = _mm256_set_epi64x(static_cast<int64_t>(vals)...);
            else                            s.reg = _mm_set_epi64x(static_cast<int64_t>(vals)...);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_set_ps(static_cast<float>(vals)...);
            else if constexpr (Bits == 256) s.reg = _mm256_set_ps(static_cast<float>(vals)...);
            else                            s.reg = _mm_set_ps(static_cast<float>(vals)...);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_set_pd(static_cast<double>(vals)...);
            else if constexpr (Bits == 256) s.reg = _mm256_set_pd(static_cast<double>(vals)...);
            else                            s.reg = _mm_set_pd(static_cast<double>(vals)...);
        }
        return s;
    }

    template<SimdType Target, typename... Args>
    [[nodiscard]] Target set(Args... vals) noexcept
    {
        return set<typename Target::ValueType, Target::bits>(vals...);
    }
}
