#pragma once
#include "ScratchSpan.h"

#include <concepts>
#include <cstddef>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace PS_AGONY_COMMON
{
	template <ScratchData T>
	class AppendBuffer
	{
		T* startPtr = nullptr;
		std::size_t elementCount = 0;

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

		AppendBuffer() noexcept = default;

		AppendBuffer(T* start, std::size_t count = 0) noexcept :
			startPtr(start),
			elementCount(count)
		{
		}

		AppendBuffer(ScratchSpan<T>& span, std::size_t count = 0) noexcept :
			startPtr(span.data()),
			elementCount(count)
		{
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

		// Element access

		[[nodiscard]] reference operator[](size_type index) noexcept
		{
			return startPtr[index];
		}

		[[nodiscard]] const_reference operator[](size_type index) const noexcept
		{
			return startPtr[index];
		}

		[[nodiscard]] reference at(size_type index)
		{
			if (index >= elementCount)
			{
				throw std::out_of_range("AppendBuffer index out of range");
			}

			return startPtr[index];
		}

		[[nodiscard]] const_reference at(size_type index) const
		{
			if (index >= elementCount)
			{
				throw std::out_of_range("AppendBuffer index out of range");
			}

			return startPtr[index];
		}

		[[nodiscard]] reference front() noexcept
		{
			return startPtr[0];
		}

		[[nodiscard]] const_reference front() const noexcept
		{
			return startPtr[0];
		}

		[[nodiscard]] reference back() noexcept
		{
			return startPtr[elementCount - 1];
		}

		[[nodiscard]] const_reference back() const noexcept
		{
			return startPtr[elementCount - 1];
		}

		// Data and iterators

		[[nodiscard]] pointer data() noexcept
		{
			return startPtr;
		}

		[[nodiscard]] const_pointer data() const noexcept
		{
			return startPtr;
		}

		[[nodiscard]] iterator begin() noexcept
		{
			return startPtr;
		}

		[[nodiscard]] const_iterator begin() const noexcept
		{
			return startPtr;
		}

		[[nodiscard]] const_iterator cbegin() const noexcept
		{
			return startPtr;
		}

		[[nodiscard]] iterator end() noexcept
		{
			return startPtr + elementCount;
		}

		[[nodiscard]] const_iterator end() const noexcept
		{
			return startPtr + elementCount;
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

		// Append-only modifiers

		void clear() noexcept
		{
			elementCount = 0;
		}

		void resize(size_type newSize) noexcept
			requires std::default_initializable<T>
		{
			if (newSize > elementCount)
			{
				std::uninitialized_value_construct_n(end(), newSize - elementCount);
				elementCount = newSize;
			}
		}

		void resize(size_type newSize, const T& value) noexcept
			requires std::is_copy_constructible_v<T>
		{
			if (newSize > elementCount)
			{
				const T stableValue = value;
				std::uninitialized_fill_n(end(), newSize - elementCount, stableValue);
				elementCount = newSize;
			}
		}

		template <typename... Arguments>
		reference emplace_back(Arguments&&... arguments) noexcept
		{
			std::construct_at(end(), std::forward<Arguments>(arguments)...);
			++elementCount;
			return back();
		}

		void push_back(const T& value) noexcept
			requires std::is_copy_constructible_v<T>
		{
			emplace_back(value);
		}

		void push_back(T&& value) noexcept
			requires std::is_move_constructible_v<T>
		{
			emplace_back(std::move(value));
		}

		void swapContents(AppendBuffer& other) noexcept
		{
			std::swap(startPtr, other.startPtr);
			std::swap(elementCount, other.elementCount);
		}
	};
}