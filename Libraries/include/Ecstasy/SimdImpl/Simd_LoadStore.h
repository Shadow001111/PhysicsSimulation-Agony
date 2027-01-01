#pragma once
#include "SimdReg.h"

namespace Ecstasy::Simd
{
    template<SimdElement T, size_t Bits = REG_WIDTH_FOR<T>>
    [[nodiscard]] Simd<T, Bits> load(const T* ptr) noexcept
    {
        Simd<T, Bits> s;
        if constexpr (IS_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_load_si512(ptr);
            else if constexpr (Bits == 256) s.reg = _mm256_load_si256(reinterpret_cast<const __m256i*>(ptr));
            else                            s.reg = _mm_load_si128(reinterpret_cast<const __m128i*>(ptr));
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_load_ps(ptr);
            else if constexpr (Bits == 256) s.reg = _mm256_load_ps(ptr);
            else                            s.reg = _mm_load_ps(ptr);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_load_pd(ptr);
            else if constexpr (Bits == 256) s.reg = _mm256_load_pd(ptr);
            else                            s.reg = _mm_load_pd(ptr);
        }
        return s;
    }

    template<SimdType Target>
    [[nodiscard]] Target load(const typename Target::ValueType* ptr) noexcept
    {
        return load<typename Target::ValueType, Target::bits>(ptr);
    }

    template<SimdElement T, size_t Bits = REG_WIDTH_FOR<T>>
    [[nodiscard]] Simd<T, Bits> loadu(const T* ptr) noexcept
    {
        Simd<T, Bits> s;
        if constexpr (IS_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_loadu_si512(ptr);
            else if constexpr (Bits == 256) s.reg = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(ptr));
            else                            s.reg = _mm_loadu_si128(reinterpret_cast<const __m128i*>(ptr));
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_loadu_ps(ptr);
            else if constexpr (Bits == 256) s.reg = _mm256_loadu_ps(ptr);
            else                            s.reg = _mm_loadu_ps(ptr);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_loadu_pd(ptr);
            else if constexpr (Bits == 256) s.reg = _mm256_loadu_pd(ptr);
            else                            s.reg = _mm_loadu_pd(ptr);
        }
        return s;
    }

    template<SimdType Target>
    [[nodiscard]] Target loadu(const typename Target::ValueType* ptr) noexcept
    {
        return loadu<typename Target::ValueType, Target::bits>(ptr);
    }

    // Loads two 32-bit values and repeats the pair across the register.
    template<SimdType Target>
    [[nodiscard]] Target loadBroadcast64(const typename Target::ValueType* ptr) noexcept
        requires IS_32BIT_INTEGER<typename Target::ValueType>
    {
        const __m128i pair = _mm_loadu_si64(ptr);

        Target s;
        #if defined(ECSTASY_SIMD_AVX512)
        if constexpr (Target::bits == 512)      s.reg = _mm512_broadcastq_epi64(pair);
        else if constexpr (Target::bits == 256) s.reg = _mm256_broadcastq_epi64(pair);
        else                                    s.reg = _mm_broadcastq_epi64(pair);
        #elif defined(ECSTASY_SIMD_AVX2)
        if constexpr (Target::bits == 256)      s.reg = _mm256_broadcastq_epi64(pair);
        else                                    s.reg = _mm_broadcastq_epi64(pair);
        #else
        s.reg = _mm_unpacklo_epi64(pair, pair);
        #endif
        return s;
    }

    template<SimdElement T, size_t Bits>
    void store(T* ptr, const Simd<T, Bits>& a) noexcept
    {
        if constexpr (IS_INTEGER<T>)
        {
            if constexpr (Bits == 512)      _mm512_store_si512(ptr, a.reg);
            else if constexpr (Bits == 256) _mm256_store_si256(reinterpret_cast<__m256i*>(ptr), a.reg);
            else                            _mm_store_si128(reinterpret_cast<__m128i*>(ptr), a.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      _mm512_store_ps(ptr, a.reg);
            else if constexpr (Bits == 256) _mm256_store_ps(ptr, a.reg);
            else                            _mm_store_ps(ptr, a.reg);
        }
        else
        {
            if constexpr (Bits == 512)      _mm512_store_pd(ptr, a.reg);
            else if constexpr (Bits == 256) _mm256_store_pd(ptr, a.reg);
            else                            _mm_store_pd(ptr, a.reg);
        }
    }

    template<SimdElement T, size_t Bits>
    void storeu(T* ptr, const Simd<T, Bits>& a) noexcept
    {
        if constexpr (IS_INTEGER<T>)
        {
            if constexpr (Bits == 512)      _mm512_storeu_si512(ptr, a.reg);
            else if constexpr (Bits == 256) _mm256_storeu_si256(reinterpret_cast<__m256i*>(ptr), a.reg);
            else                            _mm_storeu_si128(reinterpret_cast<__m128i*>(ptr), a.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      _mm512_storeu_ps(ptr, a.reg);
            else if constexpr (Bits == 256) _mm256_storeu_ps(ptr, a.reg);
            else                            _mm_storeu_ps(ptr, a.reg);
        }
        else
        {
            if constexpr (Bits == 512)      _mm512_storeu_pd(ptr, a.reg);
            else if constexpr (Bits == 256) _mm256_storeu_pd(ptr, a.reg);
            else                            _mm_storeu_pd(ptr, a.reg);
        }
    }

    // Non-temporal streaming store (requires aligned pointer; must be 16-byte aligned for 128-bit, 32-byte for 256-bit, 64-byte for 512-bit).
    template<SimdElement T, size_t Bits>
    void streamStore(T* ptr, const Simd<T, Bits>& a) noexcept
    {
        if constexpr (IS_INTEGER<T>)
        {
            if constexpr (Bits == 512)      _mm512_stream_si512(reinterpret_cast<__m512i*>(ptr), a.reg);
            else if constexpr (Bits == 256) _mm256_stream_si256(reinterpret_cast<__m256i*>(ptr), a.reg);
            else                            _mm_stream_si128(reinterpret_cast<__m128i*>(ptr), a.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      _mm512_stream_ps(ptr, a.reg);
            else if constexpr (Bits == 256) _mm256_stream_ps(ptr, a.reg);
            else                            _mm_stream_ps(ptr, a.reg);
        }
        else
        {
            if constexpr (Bits == 512)      _mm512_stream_pd(ptr, a.reg);
            else if constexpr (Bits == 256) _mm256_stream_pd(ptr, a.reg);
            else                            _mm_stream_pd(ptr, a.reg);
        }
    }

    // Non-temporal streaming load (requires aligned pointer; must be 16-byte aligned for 128-bit, 32-byte for 256-bit, 64-byte for 512-bit).
    template<SimdElement T, size_t Bits = REG_WIDTH_FOR<T>>
    [[nodiscard]] Simd<T, Bits> streamLoad(const T* ptr) noexcept
    {
        Simd<T, Bits> s;
        if constexpr (IS_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_stream_load_si512(const_cast<void*>(static_cast<const void*>(ptr)));
            else if constexpr (Bits == 256) s.reg = _mm256_stream_load_si256(reinterpret_cast<const __m256i*>(ptr));
            else                            s.reg = _mm_stream_load_si128(const_cast<__m128i*>(reinterpret_cast<const __m128i*>(ptr)));
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_castsi512_ps(_mm512_stream_load_si512(const_cast<void*>(static_cast<const void*>(ptr))));
            else if constexpr (Bits == 256) s.reg = _mm256_castsi256_ps(_mm256_stream_load_si256(reinterpret_cast<const __m256i*>(ptr)));
            else                            s.reg = _mm_castsi128_ps(_mm_stream_load_si128(const_cast<__m128i*>(reinterpret_cast<const __m128i*>(ptr))));
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_castsi512_pd(_mm512_stream_load_si512(const_cast<void*>(static_cast<const void*>(ptr))));
            else if constexpr (Bits == 256) s.reg = _mm256_castsi256_pd(_mm256_stream_load_si256(reinterpret_cast<const __m256i*>(ptr)));
            else                            s.reg = _mm_castsi128_pd(_mm_stream_load_si128(const_cast<__m128i*>(reinterpret_cast<const __m128i*>(ptr))));
        }
        return s;
    }

    template<SimdType Target>
    [[nodiscard]] Target streamLoad(const typename Target::ValueType* ptr) noexcept
    {
        return streamLoad<typename Target::ValueType, Target::bits>(ptr);
    }

    template<SimdElement T>
    void storeLowerInt64(T* ptr, const Simd<T, 128>& a) noexcept
        requires IS_I32<T>
    {
        _mm_storel_epi64(reinterpret_cast<__m128i*>(ptr), a.reg);
    }

    // Masked unaligned load and store. Masked off lanes are loaded as zero and are not accessed.
    // TODO: Emulate without AVX2.

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> maskedLoadu(const T* ptr, const SimdMask<T, Bits>& mask) noexcept
        requires (sizeof(T) >= 4 || HAS_AVX512)
    {
        Simd<T, Bits> s;
        #if defined(ECSTASY_SIMD_AVX512)
        if constexpr (IS_8BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_maskz_loadu_epi8(mask.reg, ptr);
            else if constexpr (Bits == 256) s.reg = _mm256_maskz_loadu_epi8(mask.reg, ptr);
            else                            s.reg = _mm_maskz_loadu_epi8(mask.reg, ptr);
        }
        else if constexpr (IS_16BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_maskz_loadu_epi16(mask.reg, ptr);
            else if constexpr (Bits == 256) s.reg = _mm256_maskz_loadu_epi16(mask.reg, ptr);
            else                            s.reg = _mm_maskz_loadu_epi16(mask.reg, ptr);
        }
        else if constexpr (IS_32BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_maskz_loadu_epi32(mask.reg, ptr);
            else if constexpr (Bits == 256) s.reg = _mm256_maskz_loadu_epi32(mask.reg, ptr);
            else                            s.reg = _mm_maskz_loadu_epi32(mask.reg, ptr);
        }
        else if constexpr (IS_64BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_maskz_loadu_epi64(mask.reg, ptr);
            else if constexpr (Bits == 256) s.reg = _mm256_maskz_loadu_epi64(mask.reg, ptr);
            else                            s.reg = _mm_maskz_loadu_epi64(mask.reg, ptr);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      s.reg = _mm512_maskz_loadu_ps(mask.reg, ptr);
            else if constexpr (Bits == 256) s.reg = _mm256_maskz_loadu_ps(mask.reg, ptr);
            else                            s.reg = _mm_maskz_loadu_ps(mask.reg, ptr);
        }
        else
        {
            if constexpr (Bits == 512)      s.reg = _mm512_maskz_loadu_pd(mask.reg, ptr);
            else if constexpr (Bits == 256) s.reg = _mm256_maskz_loadu_pd(mask.reg, ptr);
            else                            s.reg = _mm_maskz_loadu_pd(mask.reg, ptr);
        }
        #elif defined(ECSTASY_SIMD_AVX2)
        if constexpr (IS_32BIT_INTEGER<T>)
        {
            if constexpr (Bits == 256)  s.reg = _mm256_maskload_epi32(reinterpret_cast<const int*>(ptr), mask.reg);
            else                        s.reg = _mm_maskload_epi32(reinterpret_cast<const int*>(ptr), mask.reg);
        }
        else if constexpr (IS_64BIT_INTEGER<T>)
        {
            if constexpr (Bits == 256)  s.reg = _mm256_maskload_epi64(reinterpret_cast<const long long*>(ptr), mask.reg);
            else                        s.reg = _mm_maskload_epi64(reinterpret_cast<const long long*>(ptr), mask.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 256)  s.reg = _mm256_maskload_ps(ptr, _mm256_castps_si256(mask.reg));
            else                        s.reg = _mm_maskload_ps(ptr, _mm_castps_si128(mask.reg));
        }
        else
        {
            if constexpr (Bits == 256)  s.reg = _mm256_maskload_pd(ptr, _mm256_castpd_si256(mask.reg));
            else                        s.reg = _mm_maskload_pd(ptr, _mm_castpd_si128(mask.reg));
        }
        #else
        static_assert(detail::ALWAYS_FALSE<T>, "Masked load requires AVX2.");
        #endif
        return s;
    }

    template<SimdElement T, size_t Bits>
    void maskedStoreu(T* ptr, const SimdMask<T, Bits>& mask, const Simd<T, Bits>& a) noexcept
        requires (sizeof(T) >= 4 || HAS_AVX512)
    {
        #if defined(ECSTASY_SIMD_AVX512)
        if constexpr (IS_8BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      _mm512_mask_storeu_epi8(ptr, mask.reg, a.reg);
            else if constexpr (Bits == 256) _mm256_mask_storeu_epi8(ptr, mask.reg, a.reg);
            else                            _mm_mask_storeu_epi8(ptr, mask.reg, a.reg);
        }
        else if constexpr (IS_16BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      _mm512_mask_storeu_epi16(ptr, mask.reg, a.reg);
            else if constexpr (Bits == 256) _mm256_mask_storeu_epi16(ptr, mask.reg, a.reg);
            else                            _mm_mask_storeu_epi16(ptr, mask.reg, a.reg);
        }
        else if constexpr (IS_32BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      _mm512_mask_storeu_epi32(ptr, mask.reg, a.reg);
            else if constexpr (Bits == 256) _mm256_mask_storeu_epi32(ptr, mask.reg, a.reg);
            else                            _mm_mask_storeu_epi32(ptr, mask.reg, a.reg);
        }
        else if constexpr (IS_64BIT_INTEGER<T>)
        {
            if constexpr (Bits == 512)      _mm512_mask_storeu_epi64(ptr, mask.reg, a.reg);
            else if constexpr (Bits == 256) _mm256_mask_storeu_epi64(ptr, mask.reg, a.reg);
            else                            _mm_mask_storeu_epi64(ptr, mask.reg, a.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 512)      _mm512_mask_storeu_ps(ptr, mask.reg, a.reg);
            else if constexpr (Bits == 256) _mm256_mask_storeu_ps(ptr, mask.reg, a.reg);
            else                            _mm_mask_storeu_ps(ptr, mask.reg, a.reg);
        }
        else
        {
            if constexpr (Bits == 512)      _mm512_mask_storeu_pd(ptr, mask.reg, a.reg);
            else if constexpr (Bits == 256) _mm256_mask_storeu_pd(ptr, mask.reg, a.reg);
            else                            _mm_mask_storeu_pd(ptr, mask.reg, a.reg);
        }
        #elif defined(ECSTASY_SIMD_AVX2)
        if constexpr (IS_32BIT_INTEGER<T>)
        {
            if constexpr (Bits == 256)  _mm256_maskstore_epi32(reinterpret_cast<int*>(ptr), mask.reg, a.reg);
            else                        _mm_maskstore_epi32(reinterpret_cast<int*>(ptr), mask.reg, a.reg);
        }
        else if constexpr (IS_64BIT_INTEGER<T>)
        {
            if constexpr (Bits == 256)  _mm256_maskstore_epi64(reinterpret_cast<long long*>(ptr), mask.reg, a.reg);
            else                        _mm_maskstore_epi64(reinterpret_cast<long long*>(ptr), mask.reg, a.reg);
        }
        else if constexpr (IS_F32<T>)
        {
            if constexpr (Bits == 256)  _mm256_maskstore_ps(ptr, _mm256_castps_si256(mask.reg), a.reg);
            else                        _mm_maskstore_ps(ptr, _mm_castps_si128(mask.reg), a.reg);
        }
        else
        {
            if constexpr (Bits == 256)  _mm256_maskstore_pd(ptr, _mm256_castpd_si256(mask.reg), a.reg);
            else                        _mm_maskstore_pd(ptr, _mm_castpd_si128(mask.reg), a.reg);
        }
        #else
        static_assert(detail::ALWAYS_FALSE<T>, "Masked store requires AVX2.");
        #endif
    }
}
