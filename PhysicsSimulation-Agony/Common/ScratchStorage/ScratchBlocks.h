#pragma once
#include "ScratchBuffer.h"

#include <algorithm>
#include <cstdint>
#include <iterator>
#include <memory>
#include <vector>

namespace PS_AGONY_COMMON
{
	// A buffer shared by several spans, or locked as a whole by one dynamic array.
	struct ScratchBlock
	{
		struct FreeRange
		{
			std::size_t offset;
			std::size_t byteCount;
		};

		ScratchBuffer buffer;
		std::vector<FreeRange> freeRanges; // Sorted by offset, never adjacent.
		std::size_t liveCount = 0;

		// Capacity is reserved in advance, so releasing never allocates.
		void reserveRanges(std::size_t rangeCount)
		{
			if (freeRanges.capacity() < rangeCount)
			{
				freeRanges.reserve(rangeCount * 2);
			}
		}

		void reset() noexcept
		{
			liveCount = 0;
			freeRanges.clear();

			if (buffer.capacityBytes() != 0)
			{
				freeRanges.push_back({ 0, buffer.capacityBytes() });
			}
		}

		void lock() noexcept
		{
			liveCount = 1;
			freeRanges.clear();
		}

		// The requested bytes must lie inside one free range.
		void take(std::size_t offset, std::size_t byteCount)
		{
			reserveRanges(liveCount + 2);

			const auto range = std::prev(
				std::ranges::upper_bound(freeRanges, offset, {}, &FreeRange::offset));

			const std::size_t takenEnd = offset + byteCount;
			const std::size_t leadingBytes = offset - range->offset;
			const std::size_t trailingBytes = range->offset + range->byteCount - takenEnd;

			if (leadingBytes != 0)
			{
				range->byteCount = leadingBytes;

				if (trailingBytes != 0)
				{
					freeRanges.insert(std::next(range), { takenEnd, trailingBytes });
				}
			}
			else if (trailingBytes != 0)
			{
				*range = { takenEnd, trailingBytes };
			}
			else
			{
				freeRanges.erase(range);
			}

			++liveCount;
		}

		void giveBack(std::size_t offset, std::size_t byteCount) noexcept
		{
			if (--liveCount == 0)
			{
				reset();
				return;
			}

			const auto next = std::ranges::lower_bound(freeRanges, offset, {}, &FreeRange::offset);

			const bool mergesPrevious = next != freeRanges.begin() &&
				std::prev(next)->offset + std::prev(next)->byteCount == offset;

			const bool mergesNext = next != freeRanges.end() &&
				offset + byteCount == next->offset;

			if (mergesPrevious && mergesNext)
			{
				std::prev(next)->byteCount += byteCount + next->byteCount;
				freeRanges.erase(next);
			}
			else if (mergesPrevious)
			{
				std::prev(next)->byteCount += byteCount;
			}
			else if (mergesNext)
			{
				next->offset = offset;
				next->byteCount += byteCount;
			}
			else
			{
				freeRanges.insert(next, { offset, byteCount });
			}
		}
	};

	class ScratchBlocks;

	// Ownership of a byte range, or of a whole block when the byte count is zero.
	class ScratchLease
	{
		ScratchBlocks* blocks = nullptr;
		ScratchBlock* block = nullptr;
		std::size_t offset = 0;
		std::size_t byteCount = 0;
		std::uint64_t generation = 0;

	public:
		ScratchLease() noexcept = default;

		ScratchLease(
			ScratchBlocks& owner,
			ScratchBlock& ownedBlock,
			std::size_t rangeOffset,
			std::size_t rangeByteCount) noexcept;

		ScratchLease(const ScratchLease&) = delete;
		ScratchLease& operator=(const ScratchLease&) = delete;

		ScratchLease(ScratchLease&& other) noexcept :
			blocks(std::exchange(other.blocks, nullptr)),
			block(std::exchange(other.block, nullptr)),
			offset(other.offset),
			byteCount(other.byteCount),
			generation(other.generation)
		{
		}

		ScratchLease& operator=(ScratchLease&& other) noexcept
		{
			if (this != &other)
			{
				release();

				blocks = std::exchange(other.blocks, nullptr);
				block = std::exchange(other.block, nullptr);
				offset = other.offset;
				byteCount = other.byteCount;
				generation = other.generation;
			}

			return *this;
		}

		~ScratchLease()
		{
			release();
		}

		void release() noexcept;

		[[nodiscard]] bool isStale() const noexcept;

		[[nodiscard]] std::byte* data() const noexcept
		{
			return block->buffer.data<std::byte>() + offset;
		}

		[[nodiscard]] ScratchBlocks* owner() const noexcept
		{
			return blocks;
		}

		[[nodiscard]] ScratchBlock* ownedBlock() const noexcept
		{
			return block;
		}
	};

	// Not thread-safe. Sharing between threads requires a mutex around every operation.
	class ScratchBlocks
	{
		std::vector<std::unique_ptr<ScratchBlock>> blocks;
		std::uint64_t currentGeneration = 0;

		[[nodiscard]] ScratchBlock& createBlock()
		{
			auto block = std::make_unique<ScratchBlock>();
			block->reserveRanges(1);

			return *blocks.emplace_back(std::move(block));
		}

		[[nodiscard]] ScratchBlock* largestUnused(std::size_t byteLimit) const noexcept
		{
			ScratchBlock* largestBlock = nullptr;

			for (const auto& block : blocks)
			{
				if (block->liveCount != 0)
				{
					continue;
				}

				const std::size_t capacityBytes = block->buffer.capacityBytes();

				if (capacityBytes < byteLimit &&
					(!largestBlock || capacityBytes > largestBlock->buffer.capacityBytes()))
				{
					largestBlock = block.get();
				}
			}

			return largestBlock;
		}

		// Smallest unused block with at least the given capacity.
		[[nodiscard]] ScratchBlock* findUnused(std::size_t minimumBytes) const noexcept
		{
			ScratchBlock* bestBlock = nullptr;

			for (const auto& block : blocks)
			{
				if (block->liveCount != 0)
				{
					continue;
				}

				const std::size_t capacityBytes = block->buffer.capacityBytes();

				if (capacityBytes >= minimumBytes &&
					(!bestBlock || capacityBytes < bestBlock->buffer.capacityBytes()))
				{
					bestBlock = block.get();
				}
			}

			return bestBlock;
		}

	public:
		ScratchBlocks() = default;

		ScratchBlocks(const ScratchBlocks&) = delete;
		ScratchBlocks& operator=(const ScratchBlocks&) = delete;

		// Best-fit over all free ranges. The byte count must be a multiple of the alignment.
		[[nodiscard]] ScratchLease acquireRange(std::size_t byteCount, std::size_t alignment)
		{
			ScratchBlock* bestBlock = nullptr;
			std::size_t bestOffset = 0;
			std::size_t bestRangeBytes = std::numeric_limits<std::size_t>::max();

			for (const auto& block : blocks)
			{
				if (block->freeRanges.empty() || block->buffer.alignment() < alignment)
				{
					continue;
				}

				for (const ScratchBlock::FreeRange& range : block->freeRanges)
				{
					const std::size_t alignedOffset = alignUp(range.offset, alignment);

					if (range.byteCount < bestRangeBytes &&
						alignedOffset + byteCount <= range.offset + range.byteCount)
					{
						bestBlock = block.get();
						bestOffset = alignedOffset;
						bestRangeBytes = range.byteCount;
					}
				}
			}

			if (!bestBlock)
			{
				bestBlock = largestUnused(std::numeric_limits<std::size_t>::max());

				if (!bestBlock)
				{
					bestBlock = &createBlock();
				}

				bestBlock->buffer.reallocate(
					std::max(byteCount, bestBlock->buffer.capacityBytes()),
					alignment);

				bestBlock->reset();
			}

			bestBlock->take(bestOffset, byteCount);

			return ScratchLease(*this, *bestBlock, bestOffset, byteCount);
		}

		[[nodiscard]] ScratchLease acquireBlock(std::size_t byteCount)
		{
			ScratchBlock* chosenBlock = findUnused(byteCount);

			if (!chosenBlock)
			{
				chosenBlock = largestUnused(byteCount);

				if (!chosenBlock)
				{
					chosenBlock = &createBlock();
				}

				if (byteCount != 0)
				{
					chosenBlock->buffer.reallocate(byteCount);
				}
			}

			chosenBlock->lock();

			return ScratchLease(*this, *chosenBlock, 0, 0);
		}

		// Invalidates every lease.
		void giveBackAll() noexcept
		{
			++currentGeneration;

			for (const auto& block : blocks)
			{
				block->reset();
			}
		}

		void trim() noexcept
		{
			std::erase_if(blocks, [](const std::unique_ptr<ScratchBlock>& block)
				{
					return block->liveCount == 0;
				});
		}

		[[nodiscard]] std::uint64_t generation() const noexcept
		{
			return currentGeneration;
		}

		[[nodiscard]] std::size_t blockCount() const noexcept
		{
			return blocks.size();
		}

		[[nodiscard]] std::size_t blockCapacityBytes(std::size_t index) const noexcept
		{
			return blocks[index]->buffer.capacityBytes();
		}
	};

	inline ScratchLease::ScratchLease(
		ScratchBlocks& owner,
		ScratchBlock& ownedBlock,
		std::size_t rangeOffset,
		std::size_t rangeByteCount) noexcept :
		blocks(&owner),
		block(&ownedBlock),
		offset(rangeOffset),
		byteCount(rangeByteCount),
		generation(owner.generation())
	{
	}

	inline bool ScratchLease::isStale() const noexcept
	{
		return block && generation != blocks->generation();
	}

	inline void ScratchLease::release() noexcept
	{
		if (block && !isStale())
		{
			if (byteCount == 0)
			{
				block->reset();
			}
			else
			{
				block->giveBack(offset, byteCount);
			}
		}

		blocks = nullptr;
		block = nullptr;
	}
}