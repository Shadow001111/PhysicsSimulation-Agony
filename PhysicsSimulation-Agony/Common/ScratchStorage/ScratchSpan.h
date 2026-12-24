#pragma once
#include "ScratchBlocks.h"

#include <cassert>
#include <span>

namespace PS_AGONY_COMMON
{
	// Move-only owner of a fixed-size span.
	template <ScratchData T>
	class ScratchSpan
	{
		ScratchLease lease;
		std::span<T> elements;

	public:
		ScratchSpan() noexcept = default;

		ScratchSpan(ScratchLease&& spanLease, std::size_t count) noexcept :
			lease(std::move(spanLease)),
			elements(reinterpret_cast<T*>(lease.data()), count)
		{
		}

		ScratchSpan(ScratchSpan&& other) noexcept :
			lease(std::move(other.lease)),
			elements(std::exchange(other.elements, {}))
		{
		}

		ScratchSpan& operator=(ScratchSpan&& other) noexcept
		{
			if (this != &other)
			{
				lease = std::move(other.lease);
				elements = std::exchange(other.elements, {});
			}

			return *this;
		}

		void release() noexcept
		{
			lease.release();
			elements = {};
		}

		[[nodiscard]] std::span<T> view() const noexcept
		{
			return elements;
		}

		[[nodiscard]] T* data() const noexcept
		{
			return elements.data();
		}

		[[nodiscard]] std::size_t size() const noexcept
		{
			return elements.size();
		}

		[[nodiscard]] bool empty() const noexcept
		{
			return elements.empty();
		}

		[[nodiscard]] T& operator[](std::size_t index) const noexcept
		{
			assert(index < elements.size());
			return elements[index];
		}

		[[nodiscard]] auto begin() const noexcept
		{
			return elements.begin();
		}

		[[nodiscard]] auto end() const noexcept
		{
			return elements.end();
		}
	};

	// Move-only owner of equally sized spans packed into one range.
	template <ScratchData T>
	class ScratchSpans
	{
		ScratchLease lease;
		std::byte* firstByte = nullptr;
		std::size_t strideBytes = 0;
		std::size_t elementsPerSpan = 0;
		std::size_t spanCount = 0;

	public:
		class Iterator
		{
			std::byte* firstByte = nullptr;
			std::size_t strideBytes = 0;
			std::size_t elementsPerSpan = 0;
			std::size_t index = 0;

		public:
			using value_type = std::span<T>;
			using difference_type = std::ptrdiff_t;

			Iterator() noexcept = default;

			Iterator(
				std::byte* start,
				std::size_t stride,
				std::size_t count,
				std::size_t startIndex) noexcept :
				firstByte(start),
				strideBytes(stride),
				elementsPerSpan(count),
				index(startIndex)
			{
			}

			[[nodiscard]] std::span<T> operator*() const noexcept
			{
				return { reinterpret_cast<T*>(firstByte + index * strideBytes), elementsPerSpan };
			}

			Iterator& operator++() noexcept
			{
				++index;
				return *this;
			}

			Iterator operator++(int) noexcept
			{
				Iterator previous = *this;
				++index;
				return previous;
			}

			[[nodiscard]] bool operator==(const Iterator& other) const noexcept
			{
				return index == other.index;
			}
		};

		ScratchSpans() noexcept = default;

		ScratchSpans(
			ScratchLease&& spansLease,
			std::size_t count,
			std::size_t countPerSpan,
			std::size_t stride) noexcept :
			lease(std::move(spansLease)),
			firstByte(lease.data()),
			strideBytes(stride),
			elementsPerSpan(countPerSpan),
			spanCount(count)
		{
		}

		ScratchSpans(ScratchSpans&& other) noexcept :
			lease(std::move(other.lease)),
			firstByte(std::exchange(other.firstByte, nullptr)),
			strideBytes(std::exchange(other.strideBytes, 0)),
			elementsPerSpan(std::exchange(other.elementsPerSpan, 0)),
			spanCount(std::exchange(other.spanCount, 0))
		{
		}

		ScratchSpans& operator=(ScratchSpans&& other) noexcept
		{
			if (this != &other)
			{
				lease = std::move(other.lease);
				firstByte = std::exchange(other.firstByte, nullptr);
				strideBytes = std::exchange(other.strideBytes, 0);
				elementsPerSpan = std::exchange(other.elementsPerSpan, 0);
				spanCount = std::exchange(other.spanCount, 0);
			}

			return *this;
		}

		void release() noexcept
		{
			lease.release();
			firstByte = nullptr;
			strideBytes = 0;
			elementsPerSpan = 0;
			spanCount = 0;
		}

		[[nodiscard]] std::size_t size() const noexcept
		{
			return spanCount;
		}

		[[nodiscard]] bool empty() const noexcept
		{
			return spanCount == 0;
		}

		[[nodiscard]] std::span<T> operator[](std::size_t index) const noexcept
		{
			assert(index < spanCount);
			return *Iterator(firstByte, strideBytes, elementsPerSpan, index);
		}

		[[nodiscard]] Iterator begin() const noexcept
		{
			return Iterator(firstByte, strideBytes, elementsPerSpan, 0);
		}

		[[nodiscard]] Iterator end() const noexcept
		{
			return Iterator(firstByte, strideBytes, elementsPerSpan, spanCount);
		}
	};
}
