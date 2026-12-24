#pragma once

namespace PS_AGONY_COMMON
{
    // Hint that pointer may be nullptr.
    template <typename T>
    class NullablePtr
    {
        T* ptr = nullptr;
    public:
        constexpr NullablePtr() = default;
        constexpr NullablePtr(std::nullptr_t) noexcept {}
        constexpr explicit NullablePtr(T* p) noexcept : ptr(p) {}

        constexpr explicit operator bool() const noexcept { return ptr != nullptr; }
        constexpr T* get() const noexcept { return ptr; }
        constexpr T& operator*() const noexcept { return *ptr; }
        constexpr T* operator->() const noexcept { return ptr; }
    };
}
