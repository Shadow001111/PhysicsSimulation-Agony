#pragma once
#include "ScratchBlocks.h"

#include <cassert>
#include <concepts>
#include <cstring>

namespace PS_AGONY_COMMON
{
	// Growing invalidates pointers, references and iterators into the array.
	template <ScratchData T>
	class DynamicScratch
	{
		static constexpr std::size_t MINIMUM_CAPACITY = 8;

		ScratchLease lease;
		ScratchBuffer* scratchBuffer = nullptr;
		std::size_t elementCount = 0;

		[[nodiscard]] std::size_t indexOf(const T* position) const noexcept
		{
			assert(position >= begin() && position <= end());

			return static_cast<std::size_t>(position - data());
		}

		void copyInto(ScratchBuffer& destination) const noexcept
		{
			if (elementCount != 0)
			{
				std::memcpy(destination.data<T>(), data(), elementCount * sizeof(T));
			}
		}

	public:
		using value_type = T;
		using size_type = std::size_t;
		using difference_type = std::ptrdiff_t;

		using reference = T&;
		using const_reference = const T&;

		using pointer = T*;
		using const_pointer = const T*;

		using iterator = T*;
		using const_iterator = const T*;

		using reverse_iterator = std::reverse_iterator<iterator>;
		using const_reverse_iterator = std::reverse_iterator<const_iterator>;

		// Constructors

		DynamicScratch() noexcept = default;

		explicit DynamicScratch(ScratchBuffer& buffer) noexcept :
			scratchBuffer(&buffer)
		{
		}

		DynamicScratch(ScratchBlocks& blocks, size_type initialCapacity) :
			lease(blocks.acquireBlock(
				scratchByteCount(initialCapacity, sizeof(T), SCRATCH_ALIGNMENT))),
			scratchBuffer(&lease.ownedBlock()->buffer)
		{
		}

		DynamicScratch(const DynamicScratch&) = delete;
		DynamicScratch& operator=(const DynamicScratch&) = delete;

		DynamicScratch(DynamicScratch&& other) noexcept :
			lease(std::move(other.lease)),
			scratchBuffer(std::exchange(other.scratchBuffer, nullptr)),
			elementCount(std::exchange(other.elementCount, 0))
		{
		}

		DynamicScratch& operator=(DynamicScratch&& other) noexcept
		{
			if (this != &other)
			{
				lease = std::move(other.lease);
				scratchBuffer = std::exchange(other.scratchBuffer, nullptr);
				elementCount = std::exchange(other.elementCount, 0);
			}

			return *this;
		}

		~DynamicScratch() = default;

		// Returns a pooled block early. A scratch over an external buffer is only cleared.
		void release() noexcept
		{
			elementCount = 0;

			if (lease.owner())
			{
				lease.release();
				scratchBuffer = nullptr;
			}
		}

		// Capacity

		[[nodiscard]] bool empty() const noexcept
		{
			return elementCount == 0;
		}

		[[nodiscard]] size_type size() const noexcept
		{
			return elementCount;
		}

		[[nodiscard]] size_type capacity() const noexcept
		{
			return scratchBuffer ? scratchBuffer->capacity<T>() : 0;
		}

		[[nodiscard]] size_type capacityBytes() const noexcept
		{
			return scratchBuffer ? scratchBuffer->capacityBytes() : 0;
		}

		[[nodiscard]] size_type max_size() const noexcept
		{
			return (std::numeric_limits<size_type>::max() - SCRATCH_ALIGNMENT) / sizeof(T);
		}

		void reserve(size_type minimumCapacity)
		{
			if (minimumCapacity <= capacity())
			{
				return;
			}

			assert(!lease.isStale());

			const size_type newCapacity =
				std::max({ minimumCapacity, capacity() * 2, MINIMUM_CAPACITY });

			assert(scratchBuffer != nullptr);

			ScratchBuffer newBuffer;
			newBuffer.reallocate(
				scratchByteCount(newCapacity, sizeof(T), SCRATCH_ALIGNMENT));

			copyInto(newBuffer);
			scratchBuffer->swap(newBuffer);
		}

		// Element access

		[[nodiscard]] reference operator[](size_type index) noexcept
		{
			assert(index < elementCount);
			return data()[index];
		}

		[[nodiscard]] const_reference operator[](size_type index) const noexcept
		{
			assert(index < elementCount);
			return data()[index];
		}

		[[nodiscard]] reference at(size_type index)
		{
			if (index >= elementCount)
			{
				throw std::out_of_range("DynamicScratch index out of range");
			}

			return data()[index];
		}

		[[nodiscard]] const_reference at(size_type index) const
		{
			if (index >= elementCount)
			{
				throw std::out_of_range("DynamicScratch index out of range");
			}

			return data()[index];
		}

		[[nodiscard]] reference front() noexcept
		{
			assert(!empty());
			return data()[0];
		}

		[[nodiscard]] const_reference front() const noexcept
		{
			assert(!empty());
			return data()[0];
		}

		[[nodiscard]] reference back() noexcept
		{
			assert(!empty());
			return data()[elementCount - 1];
		}

		[[nodiscard]] const_reference back() const noexcept
		{
			assert(!empty());
			return data()[elementCount - 1];
		}

		// Data and iterators

		[[nodiscard]] pointer data() noexcept
		{
			return scratchBuffer ? scratchBuffer->data<T>() : nullptr;
		}

		[[nodiscard]] const_pointer data() const noexcept
		{
			return scratchBuffer ? scratchBuffer->data<T>() : nullptr;
		}

		[[nodiscard]] iterator begin() noexcept
		{
			return data();
		}

		[[nodiscard]] const_iterator begin() const noexcept
		{
			return data();
		}

		[[nodiscard]] const_iterator cbegin() const noexcept
		{
			return data();
		}

		[[nodiscard]] iterator end() noexcept
		{
			return data() + elementCount;
		}

		[[nodiscard]] const_iterator end() const noexcept
		{
			return data() + elementCount;
		}

		[[nodiscard]] const_iterator cend() const noexcept
		{
			return end();
		}

		[[nodiscard]] reverse_iterator rbegin() noexcept
		{
			return reverse_iterator(end());
		}

		[[nodiscard]] const_reverse_iterator rbegin() const noexcept
		{
			return const_reverse_iterator(end());
		}

		[[nodiscard]] const_reverse_iterator crbegin() const noexcept
		{
			return rbegin();
		}

		[[nodiscard]] reverse_iterator rend() noexcept
		{
			return reverse_iterator(begin());
		}

		[[nodiscard]] const_reverse_iterator rend() const noexcept
		{
			return const_reverse_iterator(begin());
		}

		[[nodiscard]] const_reverse_iterator crend() const noexcept
		{
			return rend();
		}

		// Modifiers

		// Adopts elements constructed directly in the reserved storage.
		void commitSize(size_type newSize) noexcept
		{
			assert(newSize <= capacity());
			elementCount = newSize;
		}

		void clear() noexcept
		{
			elementCount = 0;
		}

		void resize(size_type newSize)
			requires std::default_initializable<T>
		{
			if (newSize > elementCount)
			{
				reserve(newSize);
				std::uninitialized_value_construct_n(end(), newSize - elementCount);
			}

			elementCount = newSize;
		}

		void resize(size_type newSize, const T& value)
			requires std::is_copy_constructible_v<T>
		{
			if (newSize > elementCount)
			{
				// The value may refer to an element of this array.
				const T stableValue = value;

				reserve(newSize);
				std::uninitialized_fill_n(end(), newSize - elementCount, stableValue);
			}

			elementCount = newSize;
		}

		template <typename... Arguments>
		reference emplace_back(Arguments&&... arguments)
		{
			if (elementCount == capacity())
			{
				// The arguments may refer to an element of this array.
				T value(std::forward<Arguments>(arguments)...);

				reserve(elementCount + 1);
				std::construct_at(end(), std::move(value));
			}
			else
			{
				std::construct_at(end(), std::forward<Arguments>(arguments)...);
			}

			++elementCount;

			return back();
		}

		void push_back(const T& value)
			requires std::is_copy_constructible_v<T>
		{
			emplace_back(value);
		}

		void push_back(T&& value)
			requires std::is_move_constructible_v<T>
		{
			emplace_back(std::move(value));
		}

		void pop_back() noexcept
		{
			assert(!empty());
			--elementCount;
		}

		// Exchanges pointers only. No elements are copied.
		void swapContents(DynamicScratch& other) noexcept
		{
			assert(scratchBuffer != nullptr && other.scratchBuffer != nullptr);

			scratchBuffer->swap(*other.scratchBuffer);
			std::swap(elementCount, other.elementCount);
		}

		// Insert

		template <typename... Arguments>
			requires std::is_constructible_v<T, Arguments...>
		iterator emplace(const_iterator position, Arguments&&... arguments)
		{
			const size_type index = indexOf(position);

			T value(std::forward<Arguments>(arguments)...);

			reserve(elementCount + 1);

			T* target = data() + index;

			std::memmove(target + 1, target, (elementCount - index) * sizeof(T));
			std::construct_at(target, std::move(value));
			++elementCount;

			return target;
		}

		iterator insert(const_iterator position, const T& value)
			requires std::is_copy_constructible_v<T>
		{
			return emplace(position, value);
		}

		iterator insert(const_iterator position, T&& value)
			requires std::is_move_constructible_v<T>
		{
			return emplace(position, std::move(value));
		}

		// The source range must not belong to this array.
		template <std::input_iterator Iterator, std::sentinel_for<Iterator> Sentinel>
			requires std::is_constructible_v<T, std::iter_reference_t<Iterator>>&&
		std::swappable<T>
			iterator insert(const_iterator position, Iterator first, Sentinel last)
		{
			const size_type index = indexOf(position);
			const size_type oldCount = elementCount;

			if constexpr (std::forward_iterator<Iterator>)
			{
				reserve(oldCount + static_cast<size_type>(std::ranges::distance(first, last)));
			}

			for (; first != last; ++first)
			{
				emplace_back(*first);
			}

			std::rotate(data() + index, data() + oldCount, end());

			return data() + index;
		}

		// Erase

		iterator erase(const_iterator position) noexcept
		{
			return erase(position, position + 1);
		}

		iterator erase(const_iterator first, const_iterator last) noexcept
		{
			const size_type firstIndex = indexOf(first);
			const size_type lastIndex = indexOf(last);

			assert(firstIndex <= lastIndex);

			if (firstIndex != lastIndex)
			{
				std::memmove(
					data() + firstIndex,
					data() + lastIndex,
					(elementCount - lastIndex) * sizeof(T));

				elementCount -= lastIndex - firstIndex;
			}

			return data() + firstIndex;
		}

		// ScratchBuffer access

		[[nodiscard]] ScratchBuffer& buffer() noexcept
		{
			assert(scratchBuffer != nullptr);
			return *scratchBuffer;
		}

		[[nodiscard]] const ScratchBuffer& buffer() const noexcept
		{
			assert(scratchBuffer != nullptr);
			return *scratchBuffer;
		}
	};

	// Standalone dynamic array with its own buffer, outside any pool.
	template <ScratchData T>
	class OwningDynamicScratch
	{
		ScratchBuffer bufferStorage;
		DynamicScratch<T> scratchStorage;

	public:
		OwningDynamicScratch() noexcept :
			scratchStorage(bufferStorage)
		{
		}

		OwningDynamicScratch(const OwningDynamicScratch&) = delete;
		OwningDynamicScratch& operator=(const OwningDynamicScratch&) = delete;

		OwningDynamicScratch(OwningDynamicScratch&&) = delete;
		OwningDynamicScratch& operator=(OwningDynamicScratch&&) = delete;

		[[nodiscard]] DynamicScratch<T>& get() noexcept
		{
			return scratchStorage;
		}

		[[nodiscard]] const DynamicScratch<T>& get() const noexcept
		{
			return scratchStorage;
		}

		[[nodiscard]] ScratchBuffer& buffer() noexcept
		{
			return bufferStorage;
		}

		[[nodiscard]] const ScratchBuffer& buffer() const noexcept
		{
			return bufferStorage;
		}

		[[nodiscard]] DynamicScratch<T>* operator->() noexcept
		{
			return &scratchStorage;
		}

		[[nodiscard]] const DynamicScratch<T>* operator->() const noexcept
		{
			return &scratchStorage;
		}

		[[nodiscard]] DynamicScratch<T>& operator*() noexcept
		{
			return scratchStorage;
		}

		[[nodiscard]] const DynamicScratch<T>& operator*() const noexcept
		{
			return scratchStorage;
		}
	};
}