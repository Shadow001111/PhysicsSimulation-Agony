#pragma once
#include "SimdReg.h"

namespace Ecstasy::Simd
{
    // Reinterpret casts - zero cost, no instruction emitted.

    template<SimdType Target, SimdElement T, size_t Bits>
    [[nodiscard]] Target as(const Simd<T, Bits>& a) noexcept
    {
        using U = typename Target::ValueType;
        static_assert(Target::bits == Bits, "Reinterpret cast requires equal register width.");

        Target s;
        if constexpr (std::is_same_v<typename Target::RegType, typename Simd<T, Bits>::RegType>)
        {
            s.reg = a.reg;
        }
        else if constexpr (IS_INTEGER<U>)
        {
            if constexpr (IS_F32<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_castps_si512(a.reg);
                else if constexpr (Bits == 256) s.reg = _mm256_castps_si256(a.reg);
                else                            s.reg = _mm_castps_si128(a.reg);
            }
            else
            {
                if constexpr (Bits == 512)      s.reg = _mm512_castpd_si512(a.reg);
                else if constexpr (Bits == 256) s.reg = _mm256_castpd_si256(a.reg);
                else                            s.reg = _mm_castpd_si128(a.reg);
            }
        }
        else if constexpr (IS_F32<U>)
        {
            if constexpr (IS_INTEGER<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_castsi512_ps(a.reg);
                else if constexpr (Bits == 256) s.reg = _mm256_castsi256_ps(a.reg);
                else                            s.reg = _mm_castsi128_ps(a.reg);
            }
            else
            {
                if constexpr (Bits == 512)      s.reg = _mm512_castpd_ps(a.reg);
                else if constexpr (Bits == 256) s.reg = _mm256_castpd_ps(a.reg);
                else                            s.reg = _mm_castpd_ps(a.reg);
            }
        }
        else
        {
            if constexpr (IS_INTEGER<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_castsi512_pd(a.reg);
                else if constexpr (Bits == 256) s.reg = _mm256_castsi256_pd(a.reg);
                else                            s.reg = _mm_castsi128_pd(a.reg);
            }
            else
            {
                if constexpr (Bits == 512)      s.reg = _mm512_castps_pd(a.reg);
                else if constexpr (Bits == 256) s.reg = _mm256_castps_pd(a.reg);
                else                            s.reg = _mm_castps_pd(a.reg);
            }
        }
        return s;
    }

    template<SimdElement U, size_t Bits = SIMD_AUTO_BITS, SimdElement T, size_t SrcBits>
    [[nodiscard]] auto as(const Simd<T, SrcBits>& a) noexcept
    {
        constexpr size_t TargetBits = (Bits == SIMD_AUTO_BITS) ? SrcBits : Bits;
        return as<Simd<U, TargetBits>>(a);
    }

    // Down-sizing casts keep the low part, no instruction emitted.

    template<SimdElement T>
    [[nodiscard]] Simd<T, 128> castFrom256to128(const Simd<T, 256>& a) noexcept
    {
        Simd<T, 128> s;
        if constexpr (IS_F32<T>)       s.reg = _mm256_castps256_ps128(a.reg);
        else if constexpr (IS_F64<T>) s.reg = _mm256_castpd256_pd128(a.reg);
        else                             s.reg = _mm256_castsi256_si128(a.reg);
        return s;
    }

    template<SimdElement T>
    [[nodiscard]] Simd<T, 256> castFrom512to256(const Simd<T, 512>& a) noexcept
    {
        Simd<T, 256> s;
        if constexpr (IS_F32<T>)       s.reg = _mm512_castps512_ps256(a.reg);
        else if constexpr (IS_F64<T>) s.reg = _mm512_castpd512_pd256(a.reg);
        else                             s.reg = _mm512_castsi512_si256(a.reg);
        return s;
    }

    template<SimdElement T>
    [[nodiscard]] Simd<T, 128> castFrom512to128(const Simd<T, 512>& a) noexcept
    {
        Simd<T, 128> s;
        if constexpr (IS_F32<T>)       s.reg = _mm512_castps512_ps128(a.reg);
        else if constexpr (IS_F64<T>) s.reg = _mm512_castpd512_pd128(a.reg);
        else                             s.reg = _mm512_castsi512_si128(a.reg);
        return s;
    }
}
