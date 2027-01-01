#pragma once
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <immintrin.h>

namespace Ecstasy::Simd
{
    // Register width.
    #if defined(__AVX512F__) && defined(__AVX512VL__) && defined(__AVX512DQ__) && defined(__AVX512BW__)
        inline constexpr size_t REG_MAX_WIDTH = 512;
        #define ECSTASY_SIMD_AVX512
        #define ECSTASY_SIMD_AVX2
    #elif defined(__AVX2__)
        inline constexpr size_t REG_MAX_WIDTH = 256;
        #define ECSTASY_SIMD_AVX2
    #elif defined(__AVX__)
        inline constexpr size_t REG_MAX_WIDTH = 256;
        #define ECSTASY_SIMD_AVX1
    #else
        #if (defined(__clang__) || defined(__GNUC__)) && !defined(__SSE4_1__)
            #error "Ecstasy SIMD requires at least SSE4.1. Bare SSE2 is not supported."
        #endif
            inline constexpr size_t REG_MAX_WIDTH = 128;
        #define ECSTASY_SIMD_SSE
    #endif

    inline constexpr size_t REG_MAX_BYTES = REG_MAX_WIDTH / 8;
    inline constexpr bool HAS_AVX512 = REG_MAX_WIDTH == 512;

    // Bit width derived from the source register.
    inline constexpr size_t SIMD_AUTO_BITS = 0;

    // Features.
    #if defined(__FMA__) || (defined(_MSC_VER) && defined(__AVX2__))
        #define ECSTASY_HAS_FMA 1
    #else
        #define ECSTASY_HAS_FMA 0
    #endif

    // Allowed element types.
    template<typename T>
    concept SimdElement =
        std::is_same_v<T, int8_t> || std::is_same_v<T, int16_t> ||
        std::is_same_v<T, uint8_t> || std::is_same_v<T, uint16_t> ||
        std::is_same_v<T, int32_t> || std::is_same_v<T, int64_t> ||
        std::is_same_v<T, uint32_t> || std::is_same_v<T, uint64_t> ||
        std::is_same_v<T, float> || std::is_same_v<T, double>;

    // Element type traits.
    template<typename T> inline constexpr bool IS_I8 = std::is_same_v<T, int8_t>;
    template<typename T> inline constexpr bool IS_I16 = std::is_same_v<T, int16_t>;
    template<typename T> inline constexpr bool IS_U8 = std::is_same_v<T, uint8_t>;
    template<typename T> inline constexpr bool IS_U16 = std::is_same_v<T, uint16_t>;
    template<typename T> inline constexpr bool IS_I32 = std::is_same_v<T, int32_t>;
    template<typename T> inline constexpr bool IS_I64 = std::is_same_v<T, int64_t>;
    template<typename T> inline constexpr bool IS_U32 = std::is_same_v<T, uint32_t>;
    template<typename T> inline constexpr bool IS_U64 = std::is_same_v<T, uint64_t>;
    template<typename T> inline constexpr bool IS_F32 = std::is_same_v<T, float>;
    template<typename T> inline constexpr bool IS_F64 = std::is_same_v<T, double>;

    template<typename T> inline constexpr bool IS_INTEGER = std::is_integral_v<T>;
    template<typename T> inline constexpr bool IS_UNSIGNED_INTEGER = std::is_unsigned_v<T>;
    template<typename T> inline constexpr bool IS_8BIT_INTEGER = IS_I8<T> || IS_U8<T>;
    template<typename T> inline constexpr bool IS_16BIT_INTEGER = IS_I16<T> || IS_U16<T>;
    template<typename T> inline constexpr bool IS_32BIT_INTEGER = IS_I32<T> || IS_U32<T>;
    template<typename T> inline constexpr bool IS_64BIT_INTEGER = IS_I64<T> || IS_U64<T>;
    template<typename T> inline constexpr bool IS_REAL = IS_F32<T> || IS_F64<T>;

    // Default register width per element type.
    // AVX1 only provides 256-bit float/double ops; 256-bit integer ops require AVX2.
    // So under AVX1-without-AVX2, integer types must default to 128 bits.
    template<typename T>
    inline constexpr size_t REG_WIDTH_FOR =
        #if defined(ECSTASY_SIMD_AVX1)
        std::is_integral_v<T> ? 128 : REG_MAX_WIDTH;
    #else
        REG_MAX_WIDTH;
    #endif

    // Register type trait.
    template<typename T, size_t Bits = REG_MAX_BYTES> struct SimdReg;
    template<> struct SimdReg<int8_t, 128> { using type = __m128i; };
    template<> struct SimdReg<int8_t, 256> { using type = __m256i; };
    template<> struct SimdReg<int8_t, 512> { using type = __m512i; };

    template<> struct SimdReg<int16_t, 128> { using type = __m128i; };
    template<> struct SimdReg<int16_t, 256> { using type = __m256i; };
    template<> struct SimdReg<int16_t, 512> { using type = __m512i; };

    template<> struct SimdReg<uint8_t, 128> { using type = __m128i; };
    template<> struct SimdReg<uint8_t, 256> { using type = __m256i; };
    template<> struct SimdReg<uint8_t, 512> { using type = __m512i; };

    template<> struct SimdReg<uint16_t, 128> { using type = __m128i; };
    template<> struct SimdReg<uint16_t, 256> { using type = __m256i; };
    template<> struct SimdReg<uint16_t, 512> { using type = __m512i; };

    template<> struct SimdReg<int32_t, 128> { using type = __m128i; };
    template<> struct SimdReg<int32_t, 256> { using type = __m256i; };
    template<> struct SimdReg<int32_t, 512> { using type = __m512i; };

    template<> struct SimdReg<int64_t, 128> { using type = __m128i; };
    template<> struct SimdReg<int64_t, 256> { using type = __m256i; };
    template<> struct SimdReg<int64_t, 512> { using type = __m512i; };

    template<> struct SimdReg<uint32_t, 128> { using type = __m128i; };
    template<> struct SimdReg<uint32_t, 256> { using type = __m256i; };
    template<> struct SimdReg<uint32_t, 512> { using type = __m512i; };

    template<> struct SimdReg<uint64_t, 128> { using type = __m128i; };
    template<> struct SimdReg<uint64_t, 256> { using type = __m256i; };
    template<> struct SimdReg<uint64_t, 512> { using type = __m512i; };

    template<> struct SimdReg<float, 128> { using type = __m128; };
    template<> struct SimdReg<float, 256> { using type = __m256; };
    template<> struct SimdReg<float, 512> { using type = __m512; };

    template<> struct SimdReg<double, 128> { using type = __m128d; };
    template<> struct SimdReg<double, 256> { using type = __m256d; };
    template<> struct SimdReg<double, 512> { using type = __m512d; };
    
    // Mask register type trait.
    // Native mask register on AVX512, lane-wide register otherwise.
    // TODO: Maybe if size isn't 512, keep it a simple reg.
    template<typename T, size_t Bits>
    struct SimdMaskReg
    {
        #if defined(ECSTASY_SIMD_AVX512)
        static constexpr size_t lanes = Bits / 8 / sizeof(T);
        using type = std::conditional_t<lanes == 64, __mmask64,
            std::conditional_t<lanes == 32, __mmask32,
            std::conditional_t<lanes == 16, __mmask16, __mmask8>>>;
        #else
        using type = typename SimdReg<T, Bits>::type;
        #endif
    };

    // Simd register.
    template<SimdElement T, size_t Bits = REG_WIDTH_FOR<T>>
    struct Simd
    {
        static_assert(Bits == 128 || Bits == 256 || Bits == 512, "Invalid bit count");
        #if !defined(ECSTASY_SIMD_AVX512)
        static_assert(Bits < 512, "512-bit SIMD requires AVX512 (F, VL, DQ, BW)");
        #endif
        #if defined(ECSTASY_SIMD_SSE)
        static_assert(Bits < 256, "256-bit SIMD requires AVX2");
        #endif
        #if defined(ECSTASY_SIMD_AVX1)
        static_assert(!(Bits == 256 && std::is_integral_v<T>),
            "256-bit integer SIMD requires AVX2 (AVX1 only supports 256-bit float/double)");
        #endif

        using ValueType = T;
        using RegType = typename SimdReg<T, Bits>::type;

        static constexpr size_t bits = Bits;
        static constexpr size_t bytes = Bits / 8;
        static constexpr size_t lanes = bytes / sizeof(T);

        RegType reg;

        Simd() = default;

        explicit Simd(const T& val) noexcept
        {
            if constexpr (IS_8BIT_INTEGER<T>)
            {
                if constexpr (Bits == 512)      reg = _mm512_set1_epi8(static_cast<char>(val));
                else if constexpr (Bits == 256) reg = _mm256_set1_epi8(static_cast<char>(val));
                else                            reg = _mm_set1_epi8(static_cast<char>(val));
            }
            else if constexpr (IS_16BIT_INTEGER<T>)
            {
                if constexpr (Bits == 512)      reg = _mm512_set1_epi16(static_cast<short>(val));
                else if constexpr (Bits == 256) reg = _mm256_set1_epi16(static_cast<short>(val));
                else                            reg = _mm_set1_epi16(static_cast<short>(val));
            }
            else if constexpr (IS_32BIT_INTEGER<T>)
            {
                if constexpr (Bits == 512)      reg = _mm512_set1_epi32(static_cast<int32_t>(val));
                else if constexpr (Bits == 256) reg = _mm256_set1_epi32(static_cast<int32_t>(val));
                else                            reg = _mm_set1_epi32(static_cast<int32_t>(val));
            }
            else if constexpr (IS_64BIT_INTEGER<T>)
            {
                if constexpr (Bits == 512)      reg = _mm512_set1_epi64(static_cast<int64_t>(val));
                else if constexpr (Bits == 256) reg = _mm256_set1_epi64x(static_cast<int64_t>(val));
                else                            reg = _mm_set1_epi64x(static_cast<int64_t>(val));
            }
            else if constexpr (IS_F32<T>)
            {
                if constexpr (Bits == 512)      reg = _mm512_set1_ps(val);
                else if constexpr (Bits == 256) reg = _mm256_set1_ps(val);
                else                            reg = _mm_set1_ps(val);
            }
            else
            {
                if constexpr (Bits == 512)      reg = _mm512_set1_pd(val);
                else if constexpr (Bits == 256) reg = _mm256_set1_pd(val);
                else                            reg = _mm_set1_pd(val);
            }
        }
    };

    // Simd comparison mask.
    template<SimdElement T, size_t Bits = REG_WIDTH_FOR<T>>
    struct SimdMask
    {
        static_assert(Bits == 128 || Bits == 256 || Bits == 512, "Invalid bit count");

        using ValueType = T;
        using RegType = typename SimdMaskReg<T, Bits>::type;

        static constexpr size_t bits = Bits;
        static constexpr size_t lanes = Bits / 8 / sizeof(T);

        RegType reg;

        SimdMask() = default;
    };

    namespace detail
    {
        template<typename...>
        inline constexpr bool ALWAYS_FALSE = false;

        template<typename S> struct IsSimd : std::false_type {};
        template<SimdElement T, size_t Bits> struct IsSimd<Simd<T, Bits>> : std::true_type {};
    }

    template<typename S>
    concept SimdType = detail::IsSimd<S>::value;
}
