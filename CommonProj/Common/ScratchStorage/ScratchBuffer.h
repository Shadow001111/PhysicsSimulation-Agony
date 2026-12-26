#pragma once
#include <cstddef>
#include <limits>
#include <new>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace PS_AGONY_COMMON
{
	inline constexpr std::size_t SCRATCH_ALIGNMENT = 64;

	template <typename T>
	concept ScratchData =
		std::is_trivially_copyable_v<T> &&
		!std::is_const_v<T> &&
		!std::is_volatile_v<T> &&
		alignof(T) <= SCRATCH_ALIGNMENT;

	// Alignment must be a power of two.
	[[nodiscard]] constexpr std::size_t alignUp(std::size_t value, std::size_t alignment) noexcept
	{
		return (value + alignment - 1) & ~(alignment - 1);
	}

	[[nodiscard]] inline std::size_t scratchByteCount(
		std::size_t count,
		std::size_t elementBytes,
		std::size_t alignment)
	{
		if (count > (std::numeric_limits<std::size_t>::max() - (alignment - 1)) / elementBytes)
		{
			throw std::length_error("Scratch capacity exceeded");
		}

		return alignUp(count * elementBytes, alignment);
	}

	class ScratchBuffer
	{
		std::byte* memory = nullptr;
		std::size_t byteCount = 0;
		std::size_t byteAlignment = SCRATCH_ALIGNMENT;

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

		// Discards the contents. The old allocation survives if the new one fails.
		void reallocate(std::size_t newByteCount, std::size_t newAlignment = SCRATCH_ALIGNMENT)
		{
			auto* newMemory = static_cast<std::byte*>(
				::operator new(newByteCount, std::align_val_t{ newAlignment }));

			release();

			memory = newMemory;
			byteCount = newByteCount;
			byteAlignment = newAlignment;
		}

		void swap(ScratchBuffer& other) noexcept
		{
			std::swap(memory, other.memory);
			std::swap(byteCount, other.byteCount);
			std::swap(byteAlignment, other.byteAlignment);
		}

		void release() noexcept
		{
			if (memory)
			{
				::operator delete(memory, std::align_val_t{ byteAlignment });

				memory = nullptr;
				byteCount = 0;
			}
		}

		template <ScratchData T>
		[[nodiscard]] T* data() noexcept
		{
			return reinterpret_cast<T*>(memory);
		}

		template <ScratchData T>
		[[nodiscard]] const T* data() const noexcept
		{
			return reinterpret_cast<const T*>(memory);
		}

		template <ScratchData T>
		[[nodiscard]] std::size_t capacity() const noexcept
		{
			return byteCount / sizeof(T);
		}

		[[nodiscard]] std::size_t capacityBytes() const noexcept
		{
			return byteCount;
		}

		[[nodiscard]] std::size_t alignment() const noexcept
		{
			return byteAlignment;
		}

		[[nodiscard]] bool empty() const noexcept
		{
			return memory == nullptr;
		}
	};
}
