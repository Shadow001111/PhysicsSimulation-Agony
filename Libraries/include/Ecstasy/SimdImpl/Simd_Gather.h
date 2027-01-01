#pragma once
#include "SimdReg.h"
#include "Simd_Reinterpret.h"
#include "Simd_LoadStore.h"

namespace Ecstasy::Simd
{
    #ifdef ECSTASY_SIMD_AVX2
    inline constexpr bool IS_GATHER_AVAILABLE = true;
    #else
    inline constexpr bool IS_GATHER_AVAILABLE = false;
    #endif

    namespace detail
    {
        template<size_t To, size_t From>
        [[nodiscard]] Simd<int32_t, To> resizeIndices(const Simd<int32_t, From>& indices) noexcept
        {
            if constexpr (To == From)                    return indices;
            else if constexpr (From == 512 && To == 256) return castFrom512to256(indices);
            else if constexpr (From == 512)              return castFrom512to128(indices);
            else                                         return castFrom256to128(indices);
        }
    }

    // TODO: 8-bit and 16-bit gather.
    template<SimdElement T, size_t Bits = REG_WIDTH_FOR<T>, size_t IdxBits>
    [[nodiscard]] Simd<T, Bits> gather(const T* ptr, const Simd<int32_t, IdxBits>& indices) noexcept
        requires (sizeof(T) >= 4)
    {
        constexpr size_t lanes = Simd<T, Bits>::lanes;
        static_assert(Simd<int32_t, IdxBits>::lanes >= lanes, "Index vector does not contain enough lanes.");

        if constexpr (IS_GATHER_AVAILABLE)
        {
            // The gather intrinsics take an index register sized for the lane count, at least 128 bits.
            constexpr size_t kIdxBits = (lanes * 32 > 128) ? lanes * 32 : 128;
            const Simd<int32_t, kIdxBits> idx = detail::resizeIndices<kIdxBits>(indices);

            Simd<T, Bits> s;
            if constexpr (IS_F32<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_i32gather_ps(idx.reg, ptr, sizeof(T));
                else if constexpr (Bits == 256) s.reg = _mm256_i32gather_ps(ptr, idx.reg, sizeof(T));
                else                            s.reg = _mm_i32gather_ps(ptr, idx.reg, sizeof(T));
            }
            else if constexpr (IS_F64<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_i32gather_pd(idx.reg, ptr, sizeof(T));
                else if constexpr (Bits == 256) s.reg = _mm256_i32gather_pd(ptr, idx.reg, sizeof(T));
                else                            s.reg = _mm_i32gather_pd(ptr, idx.reg, sizeof(T));
            }
            else if constexpr (IS_32BIT_INTEGER<T>)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_i32gather_epi32(idx.reg, ptr, sizeof(T));
                else if constexpr (Bits == 256) s.reg = _mm256_i32gather_epi32(reinterpret_cast<const int*>(ptr), idx.reg, sizeof(T));
                else                            s.reg = _mm_i32gather_epi32(reinterpret_cast<const int*>(ptr), idx.reg, sizeof(T));
            }
            else
            {
                if constexpr (Bits == 512)      s.reg = _mm512_i32gather_epi64(idx.reg, ptr, sizeof(T));
                else if constexpr (Bits == 256) s.reg = _mm256_i32gather_epi64(reinterpret_cast<const long long*>(ptr), idx.reg, sizeof(T));
                else                            s.reg = _mm_i32gather_epi64(reinterpret_cast<const long long*>(ptr), idx.reg, sizeof(T));
            }
            return s;
        }
        else
        {
            // Fallback.
            alignas(Simd<int32_t, IdxBits>::bytes) int32_t idxBuffer[Simd<int32_t, IdxBits>::lanes];
            store(idxBuffer, indices);

            alignas(Simd<T, Bits>::bytes) T buffer[lanes];
            for (size_t j = 0; j < lanes; j++)
            {
                buffer[j] = ptr[idxBuffer[j]];
            }
            return load<T, Bits>(buffer);
        }
    }

    template<SimdType Target, size_t IdxBits>
    [[nodiscard]] Target gather(const typename Target::ValueType* ptr, const Simd<int32_t, IdxBits>& indices) noexcept
    {
        return gather<typename Target::ValueType, Target::bits>(ptr, indices);
    }
}
