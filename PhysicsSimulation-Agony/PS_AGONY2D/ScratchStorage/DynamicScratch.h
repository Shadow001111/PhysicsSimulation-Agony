#pragma once
#include "ScratchBuffer.h"

#include <algorithm>
#include <cassert>
#include <concepts>
#include <cstddef>
#include <iterator>
#include <limits>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace PS_AGONY2D
{
	template <typename T>
	concept DynamicScratchData =
		ScratchData<T> &&
		std::is_trivially_copyable_v<T> &&
		!std::is_const_v<T> &&
		!std::is_volatile_v<T>;

	template <DynamicScratchData T>
	class DynamicScratch
	{
		ScratchBuffer* bufferPtr = nullptr;
		size_t elementCount = 0;

		[[nodiscard]] size_t indexOf(const T* ptr) const noexcept
		{
			assert(elementCount == 0 || (ptr >= data() && ptr <= end()));

			return elementCount == 0
				? 0
				: static_cast<size_t>(ptr - data());
		}

		void insertValue(size_t index, T value)
			requires std::is_move_constructible_v<T>&&
		std::is_move_assignable_v<T>
		{
			reserve(elementCount + 1);

			T* ptr = data();

			if (index == elementCount)
			{
				std::construct_at(ptr + elementCount, std::move(value));
			}
			else
			{
				// Construct the new final element.
				std::construct_at(ptr + elementCount,
					std::move(ptr[elementCount - 1]));

				// Shift the remaining elements.
				std::move_backward(
					ptr + index,
					ptr + elementCount - 1,
					ptr + elementCount);

				ptr[index] = std::move(value);
			}

			++elementCount;
		}

	public:
		using value_type = T;
		using size_type = size_t;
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
			bufferPtr(&buffer)
		{
		}

		DynamicScratch(const DynamicScratch&) = delete;
		DynamicScratch& operator=(const DynamicScratch&) = delete;

		DynamicScratch(DynamicScratch&& other) noexcept :
			bufferPtr(std::exchange(other.bufferPtr, nullptr)),
			elementCount(std::exchange(other.elementCount, 0))
		{
		}

		DynamicScratch& operator=(DynamicScratch&& other) noexcept
		{
			if (this != &other)
			{
				clear();

				bufferPtr = std::exchange(other.bufferPtr, nullptr);
				elementCount = std::exchange(other.elementCount, 0);
			}

			return *this;
		}

		~DynamicScratch()
		{
			clear();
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
			return bufferPtr ? bufferPtr->capacity<T>() : 0;
		}

		[[nodiscard]] size_type capacityBytes() const noexcept
		{
			return bufferPtr ? bufferPtr->capacityBytes() : 0;
		}

		[[nodiscard]] size_type max_size() const noexcept
		{
			return std::numeric_limits<size_type>::max() / sizeof(T);
		}

		void grow(size_type count)
		{
			reserve(count);
		}

		void reserve(size_type newCapacity)
		{
			if (newCapacity <= capacity())
			{
				return;
			}

			if (newCapacity > max_size()) [[unlikely]]
			{
				throw std::length_error("DynamicScratch capacity exceeded");
			}

			assert(bufferPtr != nullptr);

			// Geometric growth, like std::vector.
			size_type newCapacityValue = capacity();

			if (newCapacityValue == 0)
			{
				newCapacityValue = 8;
			}

			while (newCapacityValue < newCapacity)
			{
				if (newCapacityValue > max_size() / 2)
				{
					newCapacityValue = newCapacity;
					break;
				}

				newCapacityValue *= 2;
			}

			bufferPtr->grow<T>(newCapacityValue);
		}

		// Element access

		[[nodiscard]] reference operator[](size_type index) noexcept
		{
			return data()[index];
		}

		[[nodiscard]] const_reference operator[](size_type index) const noexcept
		{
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
			return bufferPtr ? bufferPtr->data<T>() : nullptr;
		}

		[[nodiscard]] const_pointer data() const noexcept
		{
			return bufferPtr ? bufferPtr->data<T>() : nullptr;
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
			return elementCount == 0 ? data() : data() + elementCount;
		}

		[[nodiscard]] const_iterator end() const noexcept
		{
			return elementCount == 0 ? data() : data() + elementCount;
		}

		[[nodiscard]] const_iterator cend() const noexcept
		{
			return elementCount == 0 ? data() : data() + elementCount;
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
			return const_reverse_iterator(cend());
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
			return const_reverse_iterator(cbegin());
		}

		// Modifiers

		void clear() noexcept
		{
			if (elementCount != 0)
			{
				std::destroy(data(), data() + elementCount);
				elementCount = 0;
			}
		}

		void resize(size_type newSize)
			requires std::default_initializable<T>
		{
			if (newSize < elementCount)
			{
				std::destroy(data() + newSize, data() + elementCount);
				elementCount = newSize;
				return;
			}

			if (newSize == elementCount)
			{
				return;
			}

			reserve(newSize);

			while (elementCount < newSize)
			{
				std::construct_at(data() + elementCount);
				++elementCount;
			}
		}

		void resize(size_type newSize, const T& value)
			requires std::is_copy_constructible_v<T>
		{
			if (newSize < elementCount)
			{
				std::destroy(data() + newSize, data() + elementCount);
				elementCount = newSize;
				return;
			}

			if (newSize == elementCount)
			{
				return;
			}

			// Preserve value if it refers to an existing element.
			T stableValue = value;

			reserve(newSize);

			while (elementCount < newSize)
			{
				std::construct_at(data() + elementCount, stableValue);
				++elementCount;
			}
		}

		template <typename... Args>
		reference emplace_back(Args&&... args)
		{
			if (elementCount == capacity())
			{
				reserve(elementCount + 1);
			}

			T* ptr = data() + elementCount;

			std::construct_at(ptr, std::forward<Args>(args)...);
			++elementCount;

			return *ptr;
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

			std::destroy_at(data() + elementCount - 1);
			--elementCount;
		}

		// Exchanges elements and allocations. Each scratch keeps its own ScratchBuffer object.
		void swapContents(DynamicScratch& other) noexcept
		{
			assert(bufferPtr != nullptr && other.bufferPtr != nullptr);

			bufferPtr->swap(*other.bufferPtr);
			std::swap(elementCount, other.elementCount);
		}

		// Insert

		iterator insert(const_iterator pos, const T& value)
			requires std::is_copy_constructible_v<T>&&
		std::is_move_constructible_v<T>&&
			std::is_move_assignable_v<T>
		{
			const size_type index = indexOf(pos);

			insertValue(index, T(value));

			return data() + index;
		}

		iterator insert(const_iterator pos, T&& value)
			requires std::is_move_constructible_v<T>&&
		std::is_move_assignable_v<T>
		{
			const size_type index = indexOf(pos);

			insertValue(index, std::move(value));

			return data() + index;
		}

		template <std::forward_iterator InputIt,
			std::sentinel_for<InputIt> Sentinel>
		iterator insert(const_iterator pos, InputIt first, Sentinel last)
			requires std::is_constructible_v<T, std::iter_reference_t<InputIt>>&&
		std::is_assignable_v<T&, std::iter_reference_t<InputIt>>&&
			std::is_move_constructible_v<T>&&
			std::is_move_assignable_v<T>
		{
			const size_type index = indexOf(pos);
			const size_type oldSize = elementCount;

			const size_type count = static_cast<size_type>(
				std::ranges::distance(first, last));

			if (count == 0)
				return data() + index;

			if (count > max_size() - oldSize)
				throw std::length_error("DynamicScratch capacity exceeded");

			reserve(oldSize + count);

			T* ptr = data();

			for (size_type src = oldSize; src > index; --src)
			{
				const size_type from = src - 1;
				const size_type to = from + count;

				if (to >= oldSize)
					std::construct_at(ptr + to, std::move(ptr[from]));
				else
					ptr[to] = std::move(ptr[from]);
			}

			for (size_type i = 0; i < count; ++i, ++first)
			{
				const size_type dst = index + i;

				if (dst < oldSize)
					ptr[dst] = *first;
				else
					std::construct_at(ptr + dst, *first);
			}

			elementCount = oldSize + count;

			return ptr + index;
		}

		template <std::input_iterator InputIt,
			std::sentinel_for<InputIt> Sentinel>
			requires (!std::forward_iterator<InputIt>) &&
		std::is_constructible_v<T, std::iter_reference_t<InputIt>>&&
			std::is_move_constructible_v<T>&&
			std::is_move_assignable_v<T>
			iterator insert(const_iterator pos, InputIt first, Sentinel last)
		{
			const size_type index = indexOf(pos);
			size_type currentIndex = index;

			for (; first != last; ++first, ++currentIndex)
				insertValue(currentIndex, T(*first));

			return data() + index;
		}

		// Emplace

		template <typename... Args>
		iterator emplace(const_iterator pos, Args&&... args)
			requires std::is_constructible_v<T, Args...>&&
		std::is_move_constructible_v<T>&&
			std::is_move_assignable_v<T>
		{
			const size_type index = indexOf(pos);

			insertValue(index, T(std::forward<Args>(args)...));

			return data() + index;
		}

		// Erase

		iterator erase(const_iterator pos)
			requires std::is_move_assignable_v<T>
		{
			return erase(pos, pos + 1);
		}

		iterator erase(const_iterator first, const_iterator last)
			requires std::is_move_assignable_v<T>
		{
			const size_type firstIndex = indexOf(first);
			const size_type lastIndex = indexOf(last);

			assert(firstIndex <= lastIndex);

			const size_type removedCount = lastIndex - firstIndex;

			if (removedCount == 0)
			{
				return data() + firstIndex;
			}

			T* ptr = data();

			std::move(
				ptr + lastIndex,
				ptr + elementCount,
				ptr + firstIndex);

			std::destroy(
				ptr + elementCount - removedCount,
				ptr + elementCount);

			elementCount -= removedCount;

			return ptr + firstIndex;
		}

		// ScratchBuffer access

		[[nodiscard]] ScratchBuffer& buffer() noexcept
		{
			assert(bufferPtr != nullptr);
			return *bufferPtr;
		}

		[[nodiscard]] const ScratchBuffer& buffer() const noexcept
		{
			assert(bufferPtr != nullptr);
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

	template <DynamicScratchData T>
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