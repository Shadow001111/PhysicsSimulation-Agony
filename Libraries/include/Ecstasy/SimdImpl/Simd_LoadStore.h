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

    template<SimdElement T>
    void storeLowerInt64(T* ptr, const Simd<T, 128>& a) noexcept
        requires IS_I32<T>
    {
        _mm_storel_epi64(reinterpret_cast<__m128i*>(ptr), a.reg);
    }
}
