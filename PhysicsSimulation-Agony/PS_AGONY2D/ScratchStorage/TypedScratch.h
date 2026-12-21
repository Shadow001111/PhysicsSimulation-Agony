#pragma once
#include "ScratchBuffer.h"

namespace PS_AGONY2D
{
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