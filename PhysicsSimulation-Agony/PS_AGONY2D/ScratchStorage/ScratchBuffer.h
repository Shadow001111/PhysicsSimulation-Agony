#pragma once
#include <cstddef>
#include <cstring>
#include <limits>
#include <new>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace PS_AGONY2D
{
    inline constexpr size_t SCRATCH_ALIGNMENT = 64;

    template <typename T>
    concept ScratchData =
        std::is_trivially_copyable_v<T> &&
        !std::is_const_v<T> &&
        !std::is_volatile_v<T> &&
        alignof(T) <= SCRATCH_ALIGNMENT;

    class ScratchBuffer
    {
        std::byte* mData = nullptr;
        std::size_t mSize = 0;

    public:
        ScratchBuffer() noexcept = default;

        ~ScratchBuffer()
        {
            release();
        }

        ScratchBuffer(const ScratchBuffer&) = delete;
        ScratchBuffer& operator=(const ScratchBuffer&) = delete;

        ScratchBuffer(ScratchBuffer&&) = delete;
        ScratchBuffer& operator=(ScratchBuffer&&) = delete;

        template <ScratchData T>
        void grow(std::size_t count)
        {
            if (count > std::numeric_limits<std::size_t>::max() / sizeof(T))
            {
                throw std::length_error("ScratchBuffer capacity exceeded");
            }

            const std::size_t requiredBytes = sizeof(T) * count;

            if (requiredBytes <= mSize)
            {
                return;
            }

            // Allocate first, leaving the old allocation intact if allocation fails.
            auto* newData = static_cast<std::byte*>(
                ::operator new(
                    requiredBytes,
                    std::align_val_t{ SCRATCH_ALIGNMENT }
                    )
                );

            // Preserve the existing contents.
            if (mData)
            {
                std::memcpy(newData, mData, mSize);

                ::operator delete(
                    mData,
                    std::align_val_t{ SCRATCH_ALIGNMENT }
                    );
            }

            mData = newData;
            mSize = requiredBytes;
        }

        // Exchanges the allocations. Pointers to the data follow the memory.
        void swap(ScratchBuffer& other) noexcept
        {
            std::swap(mData, other.mData);
            std::swap(mSize, other.mSize);
        }

        void release() noexcept
        {
            if (mData)
            {
                ::operator delete(
                    mData,
                    std::align_val_t{ SCRATCH_ALIGNMENT }
                    );

                mData = nullptr;
                mSize = 0;
            }
        }

        template <ScratchData T>
        [[nodiscard]] T* data() noexcept
        {
            return reinterpret_cast<T*>(mData);
        }

        template <ScratchData T>
        [[nodiscard]] const T* data() const noexcept
        {
            return reinterpret_cast<const T*>(mData);
        }

        template <ScratchData T>
        [[nodiscard]] std::size_t capacity() const noexcept
        {
            return mSize / sizeof(T);
        }

        [[nodiscard]] std::size_t capacityBytes() const noexcept
        {
            return mSize;
        }

        [[nodiscard]] bool empty() const noexcept
        {
            return mData == nullptr;
        }
    };
}