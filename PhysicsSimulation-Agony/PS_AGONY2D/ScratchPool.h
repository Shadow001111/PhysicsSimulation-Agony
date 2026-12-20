#pragma once
#include <cstddef>
#include <deque>

#include "ScratchBuffer.h"

namespace PS_AGONY2D
{
	// TODO: Add shrink to release memory of free buffers.
	template <size_t MaxAlignment = 64>
	class ScratchPool
	{
		using Buffer = ScratchBuffer<MaxAlignment>;

		struct Entry
		{
			Buffer buffer;
			bool isInUse = false;
		};

		std::deque<Entry> entries;
	public:
		template <ScratchData<MaxAlignment> T>
		[[nodiscard]] Buffer& acquire(size_t count)
		{
			const size_t requiredBytes = sizeof(T) * count;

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

			chosenEntry->buffer.template grow<T>(count);
			chosenEntry->isInUse = true;
			return chosenEntry->buffer;
		}

		void giveBack(Buffer& buffer) noexcept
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