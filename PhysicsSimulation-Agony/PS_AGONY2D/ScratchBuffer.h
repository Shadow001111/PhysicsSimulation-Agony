#pragma once
#include <cstddef>
#include <type_traits>

#include "Ecstasy/Core/MemoryAllocation/AlignedStorage.h"

namespace PS_AGONY2D
{
	template <typename T, size_t MaxAlignment>
	concept ScratchData = std::is_trivially_destructible_v<T> && alignof(T) <= MaxAlignment;

	template <size_t MaxAlignment = 64>
	class ScratchBuffer
	{
		AlignedStorage<std::byte, MaxAlignment> storage;
	public:
		ScratchBuffer() noexcept = default;

		ScratchBuffer(const ScratchBuffer&) = delete;
		ScratchBuffer& operator=(const ScratchBuffer&) = delete;
		ScratchBuffer(ScratchBuffer&&) = delete;
		ScratchBuffer& operator=(ScratchBuffer&&) = delete;

		template <ScratchData<MaxAlignment> T>
		[[nodiscard]] T* get() noexcept
		{
			return reinterpret_cast<T*>(storage.data());
		}

		template <ScratchData<MaxAlignment> T>
		[[nodiscard]] const T* get() const noexcept
		{
			return reinterpret_cast<const T*>(storage.data());
		}

		template <ScratchData<MaxAlignment> T>
		void grow(size_t count)
		{
			const size_t requiredBytes = sizeof(T) * count;
			if (requiredBytes > storage.size())
			{
				storage.allocate(requiredBytes);
			}
		}

		template <ScratchData<MaxAlignment> T>
		[[nodiscard]] size_t capacity() const noexcept
		{
			return storage.size() / sizeof(T);
		}

		[[nodiscard]] size_t capacityBytes() const noexcept
		{
			return storage.size();
		}
	};
}