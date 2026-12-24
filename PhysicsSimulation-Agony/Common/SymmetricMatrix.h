#pragma once
#include <array>
#include <utility>
#include <span>

template <class T, size_t N>
class SymmetricMatrix
{
public:
    static constexpr size_t STORED_COUNT = N * (N + 1) / 2;

    static constexpr size_t index(size_t r, size_t c) noexcept
    {
        size_t min = std::min(r, c);
        size_t max = std::max(r, c);
        return ((max * (max + 1)) >> 1) + min;
    }

    // 'r' must be >= 'c'.
    static constexpr size_t unsafeIndex(size_t r, size_t c) noexcept
    {
        return ((r * (r + 1)) >> 1) + c;
    }
private:
    std::array<T, STORED_COUNT> mData{};
public:
    static constexpr size_t size = N;

    SymmetricMatrix() = default;
    ~SymmetricMatrix() = default;
    SymmetricMatrix(const SymmetricMatrix&) = default;
    SymmetricMatrix& operator=(const SymmetricMatrix&) = default;

    SymmetricMatrix(SymmetricMatrix&& other) noexcept
    {
        for (size_t i = 0; i < STORED_COUNT; i++)
        {
            mData[i] = std::move(other.mData[i]);
        }
    }

    SymmetricMatrix& operator=(SymmetricMatrix&& other) noexcept
    {
        if (this != &other)
        {
            for (size_t i = 0; i < STORED_COUNT; i++)
            {
                mData[i] = std::move(other.mData[i]);
            }
        }
        return *this;
    }

    constexpr T& operator()(size_t r, size_t c) noexcept
    {
        return mData[index(r, c)];
    }

    constexpr const T& operator()(size_t r, size_t c) const noexcept
    {
        return mData[index(r, c)];
    }

    std::span<T> getDirectAccess() noexcept { return mData; }
    std::span<const T> getDirectAccess() const noexcept { return mData; }
};