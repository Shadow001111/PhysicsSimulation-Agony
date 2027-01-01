#pragma once
#include "SimdReg.h"
#include "Simd_Bitwise.h"
#include "Simd_Arithmetic.h"
#include "Simd_Compare.h"
#include "Simd_Mask.h"

namespace Ecstasy::Simd
{
    // Arithmetic operators.

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> operator+(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept { return add(a, b); }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> operator-(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept { return sub(a, b); }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> operator*(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
        requires (sizeof(T) > 1 && (!IS_64BIT_INTEGER<T> || HAS_AVX512))
    {
        return mul(a, b);
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> operator/(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
        requires IS_REAL<T>
    {
        return div(a, b);
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> operator-(const Simd<T, Bits>& a) noexcept { return negate(a); }

    template<SimdElement T, size_t Bits>
    Simd<T, Bits>& operator+=(Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept { a = add(a, b); return a; }

    template<SimdElement T, size_t Bits>
    Simd<T, Bits>& operator-=(Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept { a = sub(a, b); return a; }

    template<SimdElement T, size_t Bits>
    Simd<T, Bits>& operator*=(Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
        requires (sizeof(T) > 1 && (!IS_64BIT_INTEGER<T> || HAS_AVX512))
    {
        a = mul(a, b);
        return a;
    }

    template<SimdElement T, size_t Bits>
    Simd<T, Bits>& operator/=(Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept
        requires IS_REAL<T>
    {
        a = div(a, b);
        return a;
    }

    // Bitwise operators.

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> operator&(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept { return bitwiseAnd(a, b); }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> operator|(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept { return bitwiseOr(a, b); }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> operator^(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept { return bitwiseXor(a, b); }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> operator~(const Simd<T, Bits>& a) noexcept { return bitwiseNot(a); }

    template<SimdElement T, size_t Bits>
    Simd<T, Bits>& operator&=(Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept { a = bitwiseAnd(a, b); return a; }

    template<SimdElement T, size_t Bits>
    Simd<T, Bits>& operator|=(Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept { a = bitwiseOr(a, b); return a; }

    template<SimdElement T, size_t Bits>
    Simd<T, Bits>& operator^=(Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept { a = bitwiseXor(a, b); return a; }

    // Shift operators. Right shift is logical, use arithmeticShiftRight for the arithmetic one.

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> operator<<(const Simd<T, Bits>& a, int count) noexcept
        requires (IS_INTEGER<T> && sizeof(T) > 1)
    {
        return logicalShiftLeft(a, count);
    }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] Simd<T, Bits> operator>>(const Simd<T, Bits>& a, int count) noexcept
        requires (IS_INTEGER<T> && sizeof(T) > 1)
    {
        return logicalShiftRight(a, count);
    }

    template<SimdElement T, size_t Bits>
    Simd<T, Bits>& operator<<=(Simd<T, Bits>& a, int count) noexcept
        requires (IS_INTEGER<T> && sizeof(T) > 1)
    {
        a = logicalShiftLeft(a, count);
        return a;
    }

    template<SimdElement T, size_t Bits>
    Simd<T, Bits>& operator>>=(Simd<T, Bits>& a, int count) noexcept
        requires (IS_INTEGER<T> && sizeof(T) > 1)
    {
        a = logicalShiftRight(a, count);
        return a;
    }

    // Comparison operators.

    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> operator==(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept { return compareEqual(a, b); }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> operator!=(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept { return compareNotEqual(a, b); }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> operator<(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept { return compareLess(a, b); }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> operator<=(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept { return compareLessEqual(a, b); }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> operator>(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept { return compareGreater(a, b); }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> operator>=(const Simd<T, Bits>& a, const Simd<T, Bits>& b) noexcept { return compareGreaterEqual(a, b); }

    // Mask operators.

    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> operator&(const SimdMask<T, Bits>& a, const SimdMask<T, Bits>& b) noexcept { return bitwiseAnd(a, b); }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> operator|(const SimdMask<T, Bits>& a, const SimdMask<T, Bits>& b) noexcept { return bitwiseOr(a, b); }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> operator^(const SimdMask<T, Bits>& a, const SimdMask<T, Bits>& b) noexcept { return bitwiseXor(a, b); }

    template<SimdElement T, size_t Bits>
    [[nodiscard]] SimdMask<T, Bits> operator~(const SimdMask<T, Bits>& a) noexcept { return bitwiseNot(a); }

    template<SimdElement T, size_t Bits>
    SimdMask<T, Bits>& operator&=(SimdMask<T, Bits>& a, const SimdMask<T, Bits>& b) noexcept { a = bitwiseAnd(a, b); return a; }

    template<SimdElement T, size_t Bits>
    SimdMask<T, Bits>& operator|=(SimdMask<T, Bits>& a, const SimdMask<T, Bits>& b) noexcept { a = bitwiseOr(a, b); return a; }

    template<SimdElement T, size_t Bits>
    SimdMask<T, Bits>& operator^=(SimdMask<T, Bits>& a, const SimdMask<T, Bits>& b) noexcept { a = bitwiseXor(a, b); return a; }
}
