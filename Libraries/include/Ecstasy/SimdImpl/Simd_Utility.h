#pragma once
#include "SimdReg.h"

namespace Ecstasy::Simd
{
    // Prevents the compiler from optimizing through the value.
    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> doNotOptimize(const Simd<T, Bits>& a) noexcept
    {
        Simd<T, Bits> out(a);
        #if defined(__clang__) || defined(__GNUC__)
        #if defined(ECSTASY_SIMD_AVX512)
        __asm__("" : "+v"(out.reg));
        #else
        __asm__("" : "+x"(out.reg));
        #endif
        #endif
        return out;
    }
}
