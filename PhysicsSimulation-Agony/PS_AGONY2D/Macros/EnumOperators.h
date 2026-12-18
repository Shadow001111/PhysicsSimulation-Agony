#pragma once
#include <type_traits>

#define ENUM_CLASS_STEP_OPERATORS(E)                                                  \
    constexpr E operator+(E c, std::underlying_type_t<E> shift) noexcept              \
    {                                                                                 \
        using U = std::underlying_type_t<E>;                                          \
        return static_cast<E>(static_cast<U>(c) + shift);                             \
    }                                                                                 \
                                                                                      \
    constexpr E operator-(E c, std::underlying_type_t<E> shift) noexcept              \
    {                                                                                 \
        using U = std::underlying_type_t<E>;                                          \
        return static_cast<E>(static_cast<U>(c) - shift);                             \
    }                                                                                 \
                                                                                      \
    constexpr E& operator++(E& c) noexcept                                            \
    {                                                                                 \
        c = c + 1;                                                                    \
        return c;                                                                     \
    }                                                                                 \
                                                                                      \
    constexpr E& operator--(E& c) noexcept                                            \
    {                                                                                 \
        c = c - 1;                                                                    \
        return c;                                                                     \
    }                                                                                 \
                                                                                      \
    constexpr E operator++(E& c, int) noexcept                                        \
    {                                                                                 \
        E old = c;                                                                    \
        ++c;                                                                          \
        return old;                                                                   \
    }                                                                                 \
                                                                                      \
    constexpr E operator--(E& c, int) noexcept                                        \
    {                                                                                 \
        E old = c;                                                                    \
        --c;                                                                          \
        return old;                                                                   \
    }