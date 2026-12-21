#pragma once
#include <cstddef>
#include <deque>

#include "TypedScratch.h"
#include "DynamicScratch.h"

namespace PS_AGONY2D
{
	template <typename T>
	concept ScratchDataOrVoid = std::is_void_v<T> || ScratchData<T>;

	// TODO: Add shrink to release memory of free buffers.
	class ScratchPool
	{
		struct Entry
		{
			ScratchBuffer buffer;
			bool isInUse = false;
		};

		std::deque<Entry> entries;
	public:
		// Returns best-fit array. Grows buffer.
		template <ScratchDataOrVoid T = void>
		[[nodiscard]] decltype(auto) acquire(size_t count)
		{
			using ElementType = std::conditional_t<std::is_void_v<T>, std::byte, T>;

			const size_t requiredBytes = sizeof(ElementType) * count;

			Entry* bestFitEntry = nullptr;
			Entry* largestFreeEntry = nullptr;

			for (Entry& entry : entries)
			{
				if (entry.isInUse)
				{
					continue;
				}

				const size_t entryBytes = entry.buffer.capacityBytes();

				if (entryBytes >= requiredBytes &&
					(!bestFitEntry || entryBytes < bestFitEntry->buffer.capacityBytes()))
				{
					bestFitEntry = &entry;
				}

				if (!largestFreeEntry || entryBytes > largestFreeEntry->buffer.capacityBytes())
				{
					largestFreeEntry = &entry;
				}
			}

			Entry* chosenEntry = bestFitEntry ? bestFitEntry : largestFreeEntry;
			if (!chosenEntry)
			{
				chosenEntry = &entries.emplace_back();
			}

			ScratchBuffer& buffer = chosenEntry->buffer;
			buffer.grow<ElementType>(count);
			chosenEntry->isInUse = true;

			if constexpr (std::is_void_v<T>)
			{
				return buffer;
			}
			else
			{
				return TypedScratch<T>(buffer);
			}
		}

		// Returns first free buffer.
		template <ScratchDataOrVoid T = void>
		[[nodiscard]] decltype(auto) acquire()
		{
			Entry* chosenEntry = nullptr;

			for (Entry& entry : entries)
			{
				if (!entry.isInUse)
				{
					chosenEntry = &entry;
					break;
				}
			}

			if (!chosenEntry)
			{
				chosenEntry = &entries.emplace_back();
			}

			chosenEntry->isInUse = true;

			ScratchBuffer& buffer = chosenEntry->buffer;

			if constexpr (std::is_void_v<T>)
			{
				return buffer;
			}
			else
			{
				return TypedScratch<T>(buffer);
			}
		}

		template <ScratchData T>
		void giveBack(TypedScratch<T>& scratch) noexcept
		{
			if (!scratch.bufferPointer()) return;
			giveBack(scratch.buffer());
			scratch = {}; // Set buffer pointer to nullptr;
		}

		void giveBack(ScratchBuffer& buffer) noexcept
		{
			for (Entry& entry : entries)
			{
				if (&entry.buffer == &buffer)
				{
					entry.isInUse = false;
					return;
				}
			}
		}

		void giveBackAll() noexcept
		{
			for (Entry& entry : entries)
			{
				entry.isInUse = false;
			}
		}

		[[nodiscard]] size_t bufferCount() const noexcept
		{
			return entries.size();
		}

		[[nodiscard]] size_t bufferCapacityBytes(size_t index) const noexcept
		{
			return entries[index].buffer.capacityBytes();
		}
	};
}