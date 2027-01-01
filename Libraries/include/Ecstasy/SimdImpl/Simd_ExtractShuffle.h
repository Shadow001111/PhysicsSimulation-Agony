#pragma once
#include "SimdReg.h"
#include "Simd_Reinterpret.h"

namespace Ecstasy::Simd
{
    // Extract.

    template<int Index, SimdElement T>
    [[nodiscard]] Simd<T, 128> extract128From256(const Simd<T, 256>& a) noexcept
    {
        static_assert(Index == 0 || Index == 1, "Index must be 0 or 1.");

        if constexpr (Index == 0)
        {
            return castFrom256to128(a);
        }
        else
        {
            Simd<T, 128> s;
            if constexpr (IS_F32<T>)       s.reg = _mm256_extractf128_ps(a.reg, Index);
            else if constexpr (IS_F64<T>) s.reg = _mm256_extractf128_pd(a.reg, Index);
            else                             s.reg = _mm256_extracti128_si256(a.reg, Index);
            return s;
        }
    }

    template<int Index, SimdElement T>
    [[nodiscard]] Simd<T, 256> extract256From512(const Simd<T, 512>& a) noexcept
    {
        static_assert(Index == 0 || Index == 1, "Index must be 0 or 1.");

        if constexpr (Index == 0)
        {
            return castFrom512to256(a);
        }
        else
        {
            Simd<T, 256> s;
            if constexpr (IS_F32<T>)       s.reg = _mm512_extractf32x8_ps(a.reg, Index);
            else if constexpr (IS_F64<T>) s.reg = _mm512_extractf64x4_pd(a.reg, Index);
            else                             s.reg = _mm512_extracti64x4_epi64(a.reg, Index);
            return s;
        }
    }

    template<int Index, SimdElement T>
    [[nodiscard]] Simd<T, 128> extract128From512(const Simd<T, 512>& a) noexcept
    {
        static_assert(Index >= 0 && Index <= 3, "Index must be in [0, 3].");

        if constexpr (Index == 0)
        {
            return castFrom512to128(a);
        }
        else
        {
            Simd<T, 128> s;
            if constexpr (IS_F32<T>)       s.reg = _mm512_extractf32x4_ps(a.reg, Index);
            else if constexpr (IS_F64<T>) s.reg = _mm512_extractf64x2_pd(a.reg, Index);
            else                             s.reg = _mm512_extracti32x4_epi32(a.reg, Index);
            return s;
        }
    }

    // Shuffle.

    namespace detail
    {
        // Translates a 64-bit shuffle immediate (1 bit per element, 0..3)
        // into the equivalent 32-bit shuffle immediate (2 bits per dword).
        [[nodiscard]] constexpr int imm64To32(int imm) noexcept
        {
            const int b0 = imm & 1;
            const int b1 = (imm >> 1) & 1;
            return (2 * b0) | ((2 * b0 + 1) << 2) | ((2 * b1) << 4) | ((2 * b1 + 1) << 6);
        }

        // Two-register in-lane shuffle of 32-bit elements.
        // Low two results come from a, high two from b.
        template<int Imm, SimdElement T, size_t Bits>
        [[nodiscard]] Simd<T, Bits> shuffle2(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
        {
            Simd<T, Bits> s;
            if constexpr (IS_F32<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_shuffle_ps(a.reg, b.reg, Imm);
                else if constexpr (Bits == 256) s.reg = _mm256_shuffle_ps(a.reg, b.reg, Imm);
                else                            s.reg = _mm_shuffle_ps(a.reg, b.reg, Imm);
            }
            else if constexpr (Bits == 512)
            {
                s.reg = _mm512_castps_si512(_mm512_shuffle_ps(_mm512_castsi512_ps(a.reg), _mm512_castsi512_ps(b.reg), Imm));
            }
            else if constexpr (Bits == 256)
            {
                s.reg = _mm256_castps_si256(_mm256_shuffle_ps(_mm256_castsi256_ps(a.reg), _mm256_castsi256_ps(b.reg), Imm));
            }
            else
            {
                s.reg = _mm_castps_si128(_mm_shuffle_ps(_mm_castsi128_ps(a.reg), _mm_castsi128_ps(b.reg), Imm));
            }
            return s;
        }
    }

    // 32-bit: 8-bit immediate. 64-bit: 2-bit immediate. Always in-lane.
    // TODO: 8-bit and 16-bit shuffle.
    template<int Imm, SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> shuffle(const Simd<T, Bits>& a) noexcept
        requires (sizeof(T) >= 4)
    {
        if constexpr (sizeof(T) == 8)
        {
            static_assert(Imm >= 0 && Imm <= 3, "Imm must be in [0, 3] for 64-bit types.");
        }

        Simd<T, Bits> s;
        if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_shuffle_ps(a.reg, a.reg, Imm);
            else if constexpr (Bits == 256) s.reg = _mm256_shuffle_ps(a.reg, a.reg, Imm);
            else                            s.reg = _mm_shuffle_ps(a.reg, a.reg, Imm);
        }
        else if constexpr (IS_F64<T>)
        {
            // Replicate the 2-bit pattern to the upper lanes.
            if constexpr (Bits == 512)      s.reg = _mm512_shuffle_pd(a.reg, a.reg, Imm | (Imm << 2) | (Imm << 4) | (Imm << 6));
            else if constexpr (Bits == 256) s.reg = _mm256_shuffle_pd(a.reg, a.reg, Imm | (Imm << 2));
            else                            s.reg = _mm_shuffle_pd(a.reg, a.reg, Imm);
        }
        else if constexpr (IS_32BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_shuffle_epi32(a.reg, static_cast<_MM_PERM_ENUM>(Imm));
            else if constexpr (Bits == 256) s.reg = _mm256_shuffle_epi32(a.reg, Imm);
            else                            s.reg = _mm_shuffle_epi32(a.reg, Imm);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_shuffle_epi32(a.reg, static_cast<_MM_PERM_ENUM>(detail::imm64To32(Imm)));
            else if constexpr (Bits == 256) s.reg = _mm256_shuffle_epi32(a.reg, detail::imm64To32(Imm));
            else                            s.reg = _mm_shuffle_epi32(a.reg, detail::imm64To32(Imm));
        }
        return s;
    }

    // Saturating narrow of two registers. Packs within each 128-bit lane.
    // Unsigned variants take signed input.

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<int8_t, Bits> narrowSaturate16To8(const Simd<T, Bits>& low, const Simd<T, Bits>& high) noexcept
        requires IS_I16<T>
    {
        Simd<int8_t, Bits> s;
        if constexpr (Bits == 512)      s.reg = _mm512_packs_epi16(low.reg, high.reg);
        else if constexpr (Bits == 256) s.reg = _mm256_packs_epi16(low.reg, high.reg);
        else                            s.reg = _mm_packs_epi16(low.reg, high.reg);
        return s;
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<int16_t, Bits> narrowSaturate32To16(const Simd<T, Bits>& low, const Simd<T, Bits>& high) noexcept
        requires IS_I32<T>
    {
        Simd<int16_t, Bits> s;
        if constexpr (Bits == 512)      s.reg = _mm512_packs_epi32(low.reg, high.reg);
        else if constexpr (Bits == 256) s.reg = _mm256_packs_epi32(low.reg, high.reg);
        else                            s.reg = _mm_packs_epi32(low.reg, high.reg);
        return s;
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<uint8_t, Bits> narrowSaturateUnsigned16To8(const Simd<T, Bits>& low, const Simd<T, Bits>& high) noexcept
        requires IS_I16<T>
    {
        Simd<uint8_t, Bits> s;
        if constexpr (Bits == 512)      s.reg = _mm512_packus_epi16(low.reg, high.reg);
        else if constexpr (Bits == 256) s.reg = _mm256_packus_epi16(low.reg, high.reg);
        else                            s.reg = _mm_packus_epi16(low.reg, high.reg);
        return s;
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<uint16_t, Bits> narrowSaturateUnsigned32To16(const Simd<T, Bits>& low, const Simd<T, Bits>& high) noexcept
        requires IS_I32<T>
    {
        Simd<uint16_t, Bits> s;
        if constexpr (Bits == 512)      s.reg = _mm512_packus_epi32(low.reg, high.reg);
        else if constexpr (Bits == 256) s.reg = _mm256_packus_epi32(low.reg, high.reg);
        else                            s.reg = _mm_packus_epi32(low.reg, high.reg);
        return s;
    }
}