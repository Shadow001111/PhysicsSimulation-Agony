#pragma once
#include <cstddef>
#include <type_traits>

#include "Ecstasy/Core/MemoryAllocation/AlignedStorage.h"

namespace PS_AGONY2D
{
	inline constexpr size_t SCRATCH_ALIGNMENT = 64;

	template <typename T>
	concept ScratchData = std::is_trivially_destructible_v<T> && alignof(T) <= SCRATCH_ALIGNMENT;

	class ScratchBuffer
	{
		AlignedStorage<std::byte, SCRATCH_ALIGNMENT> storage;
	public:
		ScratchBuffer() noexcept = default;

		ScratchBuffer(const ScratchBuffer&) = delete;
		ScratchBuffer& operator=(const ScratchBuffer&) = delete;
		ScratchBuffer(ScratchBuffer&&) = delete;
		ScratchBuffer& operator=(ScratchBuffer&&) = delete;

		template <ScratchData T>
		void grow(size_t count)
		{
			const size_t requiredBytes = sizeof(T) * count;
			if (requiredBytes > storage.size())
			{
				storage.allocate(requiredBytes);
			}
		}

		template <ScratchData T>
		[[nodiscard]] T* data() noexcept
		{
			return reinterpret_cast<T*>(storage.data());
		}

		template <ScratchData T>
		[[nodiscard]] const T* data() const noexcept
		{
			return reinterpret_cast<const T*>(storage.data());
		}

		template <ScratchData T>
		[[nodiscard]] size_t capacity() const noexcept
		{
			return storage.size() / sizeof(T);
		}

		[[nodiscard]] size_t capacityBytes() const noexcept
		{
			return storage.size();
		}
	};

	template <ScratchData T>
	class TypedScratch
	{
		template <ScratchData>
		friend class TypedScratch;

		ScratchBuffer* bufferPtr = nullptr;

	public:
		TypedScratch() noexcept = default;

		TypedScratch(ScratchBuffer& buffer) noexcept :
			bufferPtr(&buffer)
		{
		}

		// Move constructor
		TypedScratch(TypedScratch&& other) noexcept :
			bufferPtr(std::exchange(other.bufferPtr, nullptr))
		{
		}

		// Move assignment
		TypedScratch& operator=(TypedScratch&& other) noexcept
		{
			if (this != &other)
			{
				bufferPtr = std::exchange(other.bufferPtr, nullptr);
			}

			return *this;
		}

		// Converting move constructor
		template <ScratchData U>
		TypedScratch(TypedScratch<U>&& other) noexcept :
			bufferPtr(std::exchange(other.bufferPtr, nullptr))
		{
		}

		// Converting move assignment
		template <ScratchData U>
		TypedScratch& operator=(TypedScratch<U>&& other) noexcept
		{
			bufferPtr = std::exchange(other.bufferPtr, nullptr);
			return *this;
		}

		void grow(size_t count)
		{
			bufferPtr->grow<T>(count);
		}

		[[nodiscard]] T* data() noexcept
		{
			return bufferPtr->data<T>();
		}

		[[nodiscard]] const T* data() const noexcept
		{
			return bufferPtr->data<T>();
		}

		[[nodiscard]] size_t capacity() const noexcept
		{
			return bufferPtr->capacity<T>();
		}

		[[nodiscard]] size_t capacityBytes() const noexcept
		{
			return bufferPtr->capacityBytes();
		}

		[[nodiscard]] ScratchBuffer& buffer() noexcept
		{
			return *bufferPtr;
		}

		[[nodiscard]] const ScratchBuffer& buffer() const noexcept
		{
			return *bufferPtr;
		}

		[[nodiscard]] ScratchBuffer* bufferPointer() noexcept
		{
			return bufferPtr;
		}

		[[nodiscard]] const ScratchBuffer* bufferPointer() const noexcept
		{
			return bufferPtr;
		}
	};
}