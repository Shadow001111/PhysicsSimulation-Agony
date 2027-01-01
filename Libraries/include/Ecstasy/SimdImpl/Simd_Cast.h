#pragma once
#include <cstdint>
#include "SimdReg.h"
#include "Simd_Reinterpret.h"
#include "Simd_Construct.h"
#include "Simd_Bitwise.h"
#include "Simd_Arithmetic.h"
#include "Simd_Rounding.h"
#include "Simd_Mask.h"
#include "Simd_Compare.h"

namespace Ecstasy::Simd
{
    // Value conversions. Lane count is preserved, target register size follows from it.

    namespace detail
    {
        // Sign or zero extension, following the source signedness.
        template<SimdType Target, SimdElement T, size_t Bits>
        [[nodiscard]] Target widen(const Simd<T, Bits>& a) noexcept
        {
            using U = typename Target::ValueType;

            Target s;
            if constexpr (sizeof(T) == 1 && sizeof(U) == 2)
            {
                if constexpr (Target::bits == 512)
                {
                    if constexpr (IS_UNSIGNED_INTEGER<T>) s.reg = _mm512_cvtepu8_epi16(a.reg);
                    else                                  s.reg = _mm512_cvtepi8_epi16(a.reg);
                }
                else
                {
                    if constexpr (IS_UNSIGNED_INTEGER<T>) s.reg = _mm256_cvtepu8_epi16(a.reg);
                    else                                  s.reg = _mm256_cvtepi8_epi16(a.reg);
                }
            }
            else if constexpr (sizeof(T) == 1 && sizeof(U) == 4)
            {
                if constexpr (IS_UNSIGNED_INTEGER<T>) s.reg = _mm512_cvtepu8_epi32(a.reg);
                else                                  s.reg = _mm512_cvtepi8_epi32(a.reg);
            }
            else if constexpr (sizeof(T) == 2 && sizeof(U) == 4)
            {
                if constexpr (Target::bits == 512)
                {
                    if constexpr (IS_UNSIGNED_INTEGER<T>) s.reg = _mm512_cvtepu16_epi32(a.reg);
                    else                                  s.reg = _mm512_cvtepi16_epi32(a.reg);
                }
                else
                {
                    if constexpr (IS_UNSIGNED_INTEGER<T>) s.reg = _mm256_cvtepu16_epi32(a.reg);
                    else                                  s.reg = _mm256_cvtepi16_epi32(a.reg);
                }
            }
            else
            {
                if constexpr (IS_UNSIGNED_INTEGER<T>) s.reg = _mm512_cvtepu16_epi64(a.reg);
                else                                  s.reg = _mm512_cvtepi16_epi64(a.reg);
            }
            return s;
        }

        // Truncating narrow.
        // TODO: Emulate without AVX512.
        template<SimdType Target, SimdElement T, size_t Bits>
        [[nodiscard]] Target narrow(const Simd<T, Bits>& a) noexcept
        {
            #if defined(ECSTASY_SIMD_AVX512)
            using U = typename Target::ValueType;

            Target s;
            if constexpr (sizeof(T) == 2)
            {
                if constexpr (Bits == 512) s.reg = _mm512_cvtepi16_epi8(a.reg);
                else                       s.reg = _mm256_cvtepi16_epi8(a.reg);
            }
            else if constexpr (sizeof(T) == 4 && sizeof(U) == 2)
            {
                if constexpr (Bits == 512) s.reg = _mm512_cvtepi32_epi16(a.reg);
                else                       s.reg = _mm256_cvtepi32_epi16(a.reg);
            }
            else if constexpr (sizeof(T) == 4)
            {
                s.reg = _mm512_cvtepi32_epi8(a.reg);
            }
            else
            {
                s.reg = _mm512_cvtepi64_epi16(a.reg);
            }
            return s;
            #else
            static_assert(ALWAYS_FALSE<Target>, "Integer narrowing requires AVX512.");
            #endif
        }
    }

    template<SimdType Target, SimdElement T, size_t Bits>
    [[nodiscard]] Target to(const Simd<T, Bits>& a) noexcept
    {
        using U = typename Target::ValueType;
        static_assert(Target::lanes == Simd<T, Bits>::lanes, "Conversion requires equal lane count.");

        if constexpr (std::is_same_v<Target, Simd<T, Bits>>)
        {
            return a;
        }
        else if constexpr (IS_INTEGER<T> && IS_INTEGER<U> && sizeof(T) < sizeof(U) && sizeof(T) <= 2)
        {
            return detail::widen<Target>(a);
        }
        else if constexpr (IS_INTEGER<T> && IS_INTEGER<U> && sizeof(T) > sizeof(U) && sizeof(U) <= 2)
        {
            return detail::narrow<Target>(a);
        }
        else if constexpr (IS_INTEGER<T> && sizeof(T) <= 2 && IS_F32<U>)
        {
            return to<Target>(to<Simd<int32_t, Target::bits>>(a));
        }
        else if constexpr (IS_F32<T> && IS_INTEGER<U> && sizeof(U) <= 2)
        {
            return to<Target>(to<Simd<int32_t, Bits>>(a));
        }
        else if constexpr (IS_F32<T> && IS_I32<U>)
        {
            Target s;
            if constexpr (Bits == 512)      s.reg = _mm512_cvttps_epi32(a.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_cvttps_epi32(a.reg);
            else                            s.reg = _mm_cvttps_epi32(a.reg);
            return s;
        }
        else if constexpr (IS_F32<T> && IS_U32<U>)
        {
            #if defined(ECSTASY_SIMD_AVX512)
            Target s;
            if constexpr (Bits == 512)      s.reg = _mm512_cvttps_epu32(a.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_cvttps_epu32(a.reg);
            else                            s.reg = _mm_cvttps_epu32(a.reg);
            return s;
            #else
            const Simd<float, Bits> bias = fillLanesWith<float, Bits>(2147483648.0f);
            const Simd<float, Bits> ge = maskToSimd(compareGreaterEqual(a, bias));
            const Simd<int32_t, Bits> truncated = to<Simd<int32_t, Bits>>(sub(a, bitwiseAnd(ge, bias)));
            const Simd<int32_t, Bits> topBit = bitwiseAnd(as<Simd<int32_t, Bits>>(ge), fillLanesWith<int32_t, Bits>(INT32_MIN));
            return as<Target>(bitwiseXor(truncated, topBit));
            #endif
        }
        else if constexpr (IS_I32<T> && IS_F32<U>)
        {
            Target s;
            if constexpr (Bits == 512)      s.reg = _mm512_cvtepi32_ps(a.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_cvtepi32_ps(a.reg);
            else                            s.reg = _mm_cvtepi32_ps(a.reg);
            return s;
        }
        else if constexpr (IS_U32<T> && IS_F32<U>)
        {
            #if defined(ECSTASY_SIMD_AVX512)
            Target s;
            if constexpr (Bits == 512)      s.reg = _mm512_cvtepu32_ps(a.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_cvtepu32_ps(a.reg);
            else                            s.reg = _mm_cvtepu32_ps(a.reg);
            return s;
            #else
            const Simd<uint32_t, Bits> biased = bitwiseXor(a, fillLanesWith<uint32_t, Bits>(0x80000000u));
            const Simd<float, Bits> asSigned = to<Simd<float, Bits>>(as<Simd<int32_t, Bits>>(biased));
            return add(asSigned, fillLanesWith<float, Bits>(2147483648.0f));
            #endif
        }
        else if constexpr (IS_I64<T> && IS_F64<U>)
        {
            #if defined(ECSTASY_SIMD_AVX512)
            Target s;
            if constexpr (Bits == 512)      s.reg = _mm512_cvtepi64_pd(a.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_cvtepi64_pd(a.reg);
            else                            s.reg = _mm_cvtepi64_pd(a.reg);
            return s;
            #else
            // Magic-number conversion, valid for |x| < 2^51.
            const Target magic = fillLanesWith<double, Bits>(static_cast<double>(0x0018000000000000));
            const Simd<int64_t, Bits> biased = add(a, as<Simd<int64_t, Bits>>(magic));
            return sub(as<Target>(biased), magic);
            #endif
        }
        else if constexpr (IS_U64<T> && IS_F64<U>)
        {
            #if defined(ECSTASY_SIMD_AVX512)
            Target s;
            if constexpr (Bits == 512)      s.reg = _mm512_cvtepu64_pd(a.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_cvtepu64_pd(a.reg);
            else                            s.reg = _mm_cvtepu64_pd(a.reg);
            return s;
            #else
            // Magic-number conversion, valid for x < 2^52.
            const Target magic = fillLanesWith<double, Bits>(static_cast<double>(0x0010000000000000));
            const Simd<uint64_t, Bits> united = bitwiseOr(a, as<Simd<uint64_t, Bits>>(magic));
            return sub(as<Target>(united), magic);
            #endif
        }
        else if constexpr (IS_F64<T> && IS_I64<U>)
        {
            #if defined(ECSTASY_SIMD_AVX512)
            Target s;
            if constexpr (Bits == 512)      s.reg = _mm512_cvttpd_epi64(a.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_cvttpd_epi64(a.reg);
            else                            s.reg = _mm_cvttpd_epi64(a.reg);
            return s;
            #else
            static_assert(detail::ALWAYS_FALSE<T, U>, "Double to int64_t conversion requires AVX512. Use realToSmallNonNegativeInteger.");
            #endif
        }
        else if constexpr (IS_F64<T> && IS_U64<U>)
        {
            #if defined(ECSTASY_SIMD_AVX512)
            Target s;
            if constexpr (Bits == 512)      s.reg = _mm512_cvttpd_epu64(a.reg);
            else if constexpr (Bits == 256) s.reg = _mm256_cvttpd_epu64(a.reg);
            else                            s.reg = _mm_cvttpd_epu64(a.reg);
            return s;
            #else
            static_assert(detail::ALWAYS_FALSE<T, U>, "Double to uint64_t conversion requires AVX512.");
            #endif
        }
        else if constexpr (IS_F64<T> && IS_I32<U>)
        {
            Target s;
            if constexpr (Bits == 512) s.reg = _mm512_cvttpd_epi32(a.reg);
            else                       s.reg = _mm256_cvttpd_epi32(a.reg);
            return s;
        }
        else if constexpr (IS_I32<T> && IS_F64<U>)
        {
            Target s;
            if constexpr (Bits == 256) s.reg = _mm512_cvtepi32_pd(a.reg);
            else                       s.reg = _mm256_cvtepi32_pd(a.reg);
            return s;
        }
        else if constexpr (IS_F32<T> && IS_F64<U>)
        {
            Target s;
            if constexpr (Bits == 256) s.reg = _mm512_cvtps_pd(a.reg);
            else                       s.reg = _mm256_cvtps_pd(a.reg);
            return s;
        }
        else if constexpr (IS_F64<T> && IS_F32<U>)
        {
            Target s;
            if constexpr (Bits == 512) s.reg = _mm512_cvtpd_ps(a.reg);
            else                       s.reg = _mm256_cvtpd_ps(a.reg);
            return s;
        }
        else
        {
            static_assert(detail::ALWAYS_FALSE<T, U>, "Unsupported conversion.");
        }
    }

    template<SimdElement U, size_t Bits = SIMD_AUTO_BITS, SimdElement T, size_t SrcBits>
    [[nodiscard]] auto to(const Simd<T, SrcBits>& a) noexcept
    {
        constexpr size_t TargetBits = (Bits == SIMD_AUTO_BITS) ? Simd<T, SrcBits>::lanes * sizeof(U) * 8 : Bits;
        static_assert(TargetBits == 128 || TargetBits == 256 || TargetBits == 512,
            "No register of the required size for a lane-preserving conversion.");
        return to<Simd<U, TargetBits>>(a);
    }

    // Truncates towards zero. Valid for values in [0, 2^23) for float and [0, 2^52) for double.
    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<std::conditional_t<IS_F64<T>, int64_t, int32_t>, Bits> realToSmallNonNegativeInteger(const Simd<T, Bits>& a) noexcept
        requires IS_REAL<T>
    {
        using Target = Simd<std::conditional_t<IS_F64<T>, int64_t, int32_t>, Bits>;

        #if defined(ECSTASY_SIMD_AVX512)
        return to<Target>(a);
        #else
        if constexpr (IS_F32<T>)
        {
            return to<Target>(a);
        }
        else
        {
            const Target magicBits = fillLanesWith<int64_t, Bits>(0x4330000000000000LL);
            const Simd<T, Bits> magic = fillLanesWith<T, Bits>(4503599627370496.0);
            const Simd<T, Bits> truncated = roundTowardsZero(a);
            const Target biased = as<Target>(add(truncated, magic));
            return sub(biased, magicBits);
        }
        #endif
    }

    // Saturating narrow. Lane count and signedness are preserved.
    // TODO: Emulate without AVX512.
    template<SimdType Target, SimdElement T, size_t Bits>
    [[nodiscard]] Target toSaturated(const Simd<T, Bits>& a) noexcept
        requires (IS_INTEGER<T> && IS_INTEGER<typename Target::ValueType>
            && IS_UNSIGNED_INTEGER<T> == IS_UNSIGNED_INTEGER<typename Target::ValueType>
            && sizeof(typename Target::ValueType) <= 2 && sizeof(typename Target::ValueType) < sizeof(T))
    {
        static_assert(Target::lanes == Simd<T, Bits>::lanes, "Conversion requires equal lane count.");

        #if defined(ECSTASY_SIMD_AVX512)
        using U = typename Target::ValueType;

        Target s;
        if constexpr (IS_UNSIGNED_INTEGER<T>)
        {
            if constexpr (sizeof(T) == 2)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_cvtusepi16_epi8(a.reg);
                else                            s.reg = _mm256_cvtusepi16_epi8(a.reg);
            }
            else if constexpr (sizeof(T) == 4 && sizeof(U) == 2)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_cvtusepi32_epi16(a.reg);
                else                            s.reg = _mm256_cvtusepi32_epi16(a.reg);
            }
            else if constexpr (sizeof(T) == 4)
            {
                s.reg = _mm512_cvtusepi32_epi8(a.reg);
            }
            else
            {
                s.reg = _mm512_cvtusepi64_epi16(a.reg);
            }
        }
        else
        {
            if constexpr (sizeof(T) == 2)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_cvtsepi16_epi8(a.reg);
                else                            s.reg = _mm256_cvtsepi16_epi8(a.reg);
            }
            else if constexpr (sizeof(T) == 4 && sizeof(U) == 2)
            {
                if constexpr (Bits == 512)      s.reg = _mm512_cvtsepi32_epi16(a.reg);
                else                            s.reg = _mm256_cvtsepi32_epi16(a.reg);
            }
            else if constexpr (sizeof(T) == 4)
            {
                s.reg = _mm512_cvtsepi32_epi8(a.reg);
            }
            else
            {
                s.reg = _mm512_cvtsepi64_epi16(a.reg);
            }
        }
        return s;
        #else
        static_assert(detail::ALWAYS_FALSE<Target>, "Saturating narrow requires AVX512.");
        #endif
    }
}
