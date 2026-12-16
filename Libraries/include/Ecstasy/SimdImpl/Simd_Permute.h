#pragma once
#include "SimdReg.h"

namespace Ecstasy::Simd
{
    // Permute 128-bit lanes from two registers.
    // Index: 0 = a.low, 1 = a.high, 2 = b.low, 3 = b.high.

    template<int Index0, int Index1, SimdElement T>
    [[nodiscard]] Simd<T, 256> permute2x128(
        const Simd<T, 256>& a,
        const Simd<T, 256>& b
    ) noexcept
    {
        static_assert(Index0 >= 0 && Index0 <= 3);
        static_assert(Index1 >= 0 && Index1 <= 3);

        constexpr int Imm = Index0 | (Index1 << 4);

        Simd<T, 256> s;

        if constexpr (IS_F32<T>)
            s.reg = _mm256_permute2f128_ps(a.reg, b.reg, Imm);
        else if constexpr (IS_F64<T>)
            s.reg = _mm256_permute2f128_pd(a.reg, b.reg, Imm);
        else
            s.reg = _mm256_permute2x128_si256(a.reg, b.reg, Imm);

        return s;
    }

    // Permute 128-bit lanes from two registers.
    // Index: 0..3 = a lanes, 4..7 = b lanes.

    template<int I0, int I1, int I2, int I3, SimdElement T>
    [[nodiscard]] Simd<T, 512> permute2x128(
        const Simd<T, 512>& a,
        const Simd<T, 512>& b
    ) noexcept
    {
        static_assert(I0 >= 0 && I0 <= 7);
        static_assert(I1 >= 0 && I1 <= 7);
        static_assert(I2 >= 0 && I2 <= 7);
        static_assert(I3 >= 0 && I3 <= 7);

        constexpr __mmask8 Mask = 0xFF;

        Simd<T, 512> s;

        if constexpr (IS_F32<T> || IS_I32<T> || IS_U32<T>)
        {
            constexpr __m512i Idx = _mm512_setr_epi32(
                (I0 % 4) * 4, (I0 % 4) * 4 + 1,
                (I0 % 4) * 4 + 2, (I0 % 4) * 4 + 3,
                (I1 % 4) * 4, (I1 % 4) * 4 + 1,
                (I1 % 4) * 4 + 2, (I1 % 4) * 4 + 3,
                (I2 % 4) * 4, (I2 % 4) * 4 + 1,
                (I2 % 4) * 4 + 2, (I2 % 4) * 4 + 3,
                (I3 % 4) * 4, (I3 % 4) * 4 + 1,
                (I3 % 4) * 4 + 2, (I3 % 4) * 4 + 3
            );

            if constexpr (IS_F32<T>)
                s.reg = _mm512_castsi512_ps(
                    _mm512_permutex2var_epi32(
                        _mm512_castps_si512(a.reg), Idx,
                        _mm512_castps_si512(b.reg)));
            else
                s.reg = _mm512_permutex2var_epi32(a.reg, Idx, b.reg);
        }
        else
        {
            constexpr __m512i Idx = _mm512_setr_epi64(
                (I0 % 4) * 2, (I0 % 4) * 2 + 1,
                (I1 % 4) * 2, (I1 % 4) * 2 + 1,
                (I2 % 4) * 2, (I2 % 4) * 2 + 1,
                (I3 % 4) * 2, (I3 % 4) * 2 + 1
            );

            if constexpr (IS_F64<T>)
                s.reg = _mm512_castsi512_pd(
                    _mm512_permutex2var_epi64(
                        _mm512_castpd_si512(a.reg), Idx,
                        _mm512_castpd_si512(b.reg)));
            else
                s.reg = _mm512_permutex2var_epi64(a.reg, Idx, b.reg);
        }

        return s;
    }
}
