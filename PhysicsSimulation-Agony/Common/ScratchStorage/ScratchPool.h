#pragma once
#include "DynamicScratch.h"
#include "ScratchSpan.h"
#include "AppendBuffer.h"

#include <bit>

namespace PS_AGONY_COMMON
{
	// The pool must outlive everything acquired from it, and is used by one thread only.
	// A dynamic array may be modified on another thread, but released on the pool's thread.
	class ScratchPool
	{
		ScratchBlocks blocks;

	public:
		ScratchPool() = default;

		ScratchPool(const ScratchPool&) = delete;
		ScratchPool& operator=(const ScratchPool&) = delete;

		// Fixed-size span, which may share a block with other spans.
		template <ScratchData T = std::byte>
		[[nodiscard]] ScratchSpan<T> acquireSpan(
			std::size_t count,
			std::size_t alignment = SCRATCH_ALIGNMENT)
		{
			assert(std::has_single_bit(alignment));

			if (count == 0)
			{
				return {};
			}

			alignment = std::max(alignment, SCRATCH_ALIGNMENT);

			const std::size_t byteCount = scratchByteCount(count, sizeof(T), alignment);

			return ScratchSpan<T>(blocks.acquireRange(byteCount, alignment), count);
		}

		// Equally sized spans in one range, each starting on its own alignment boundary.
		template <ScratchData T = std::byte>
		[[nodiscard]] ScratchSpans<T> acquireSpans(
			std::size_t spanCount,
			std::size_t countPerSpan,
			std::size_t alignment = SCRATCH_ALIGNMENT)
		{
			assert(std::has_single_bit(alignment));

			if (spanCount == 0 || countPerSpan == 0)
			{
				return {};
			}

			alignment = std::max(alignment, SCRATCH_ALIGNMENT);

			const std::size_t strideBytes = scratchByteCount(countPerSpan, sizeof(T), alignment);
			const std::size_t byteCount = scratchByteCount(spanCount, strideBytes, alignment);

			return ScratchSpans<T>(
				blocks.acquireRange(byteCount, alignment),
				spanCount,
				countPerSpan,
				strideBytes);
		}

		// Growable array, which owns a whole block.
		template <ScratchData T>
		[[nodiscard]] DynamicScratch<T> acquireDynamic(std::size_t initialCapacity = 0)
		{
			return DynamicScratch<T>(blocks, initialCapacity);
		}

		// Everything acquired earlier becomes invalid and must not be accessed.
		void giveBackAll() noexcept
		{
			blocks.giveBackAll();
		}

		// Frees the memory of unused buffers.
		void trim() noexcept
		{
			blocks.trim();
		}

		[[nodiscard]] std::size_t bufferCount() const noexcept
		{
			return blocks.blockCount();
		}

		[[nodiscard]] std::size_t bufferCapacityBytes(std::size_t index) const noexcept
		{
			return blocks.blockCapacityBytes(index);
		}
	};
}
