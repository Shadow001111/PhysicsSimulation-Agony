#pragma once
#include "PS_AGONY2D/Types/Types.h"
#include "PS_AGONY2D/ContainerUtilities.h"
#include "PS_AGONY2D/ScratchStorage/DynamicScratch.h"

#include <algorithm>
#include <bit>
#include <cstring>
#include <utility>
#include <xmmintrin.h>

namespace PS_AGONY2D
{
	struct ContactCacheSlot
	{
		uint64_t key;
		uint32_t value;
		uint32_t padding;
	};

	// Open-addressing table: uint64 collider-pair key -> uint32 index.
	// Filled after a reset, never erased from, load factor <= 0.5, linear probing.
	template <typename SlotStorage>
	struct BasicContactCache
	{
		static constexpr uint64_t EMPTY = ~0ull;
		static constexpr uint32_t NONE = ~0u;

		SlotStorage slots;
		size_t slotMask = 0;
		uint32_t hashShift = 63;
		size_t activeSlotCount = 0;

		BasicContactCache() = default;

		explicit BasicContactCache(SlotStorage storage) noexcept :
			slots(std::move(storage))
		{
		}

		static uint64_t makeKey(ObjectDenseIndex indexA, ObjectDenseIndex indexB) noexcept
		{
			static_assert(sizeof(ObjectDenseIndex) <= 4);
			return (uint64_t(indexA) << 32) | uint64_t(indexB);
		}

		static size_t slotCountFor(size_t maxEntries) noexcept
		{
			return std::bit_ceil(std::max<size_t>(maxEntries * 2, 16));
		}

		size_t slotOf(uint64_t key) const noexcept
		{
			return size_t((key * 0x9E3779B97F4A7C15ull) >> hashShift);
		}

		bool empty() const noexcept
		{
			return activeSlotCount == 0;
		}

		void reset(size_t maxEntries)
		{
			if (maxEntries == 0)
			{
				activeSlotCount = 0;
				return;
			}

			const size_t slotCount = slotCountFor(maxEntries);
			if (slots.size() < slotCount)
			{
				slots.resize(slotCount);
			}

			std::memset(slots.data(), 0xFF, slotCount * sizeof(ContactCacheSlot));
			activeSlotCount = slotCount;
			slotMask = slotCount - 1;
			hashShift = 64 - uint32_t(std::countr_zero(slotCount));
		}

		// Duplicate key: last write wins.
		void insert(uint64_t key, uint32_t value) noexcept
		{
			ContactCacheSlot* slotData = slots.data();
			size_t slotIndex = slotOf(key);
			while (true)
			{
				ContactCacheSlot& slot = slotData[slotIndex];
				if (slot.key == EMPTY || slot.key == key)
				{
					slot.key = key;
					slot.value = value;
					return;
				}
				slotIndex = (slotIndex + 1) & slotMask;
			}
		}

		uint32_t find(uint64_t key) const noexcept
		{
			const ContactCacheSlot* slotData = slots.data();
			size_t slotIndex = slotOf(key);
			while (true)
			{
				const ContactCacheSlot& slot = slotData[slotIndex];
				if (slot.key == key)
				{
					return slot.value;
				}
				if (slot.key == EMPTY)
				{
					return NONE;
				}
				slotIndex = (slotIndex + 1) & slotMask;
			}
		}

		void prefetch(uint64_t key) const noexcept
		{
			_mm_prefetch(reinterpret_cast<const char*>(slots.data() + slotOf(key)), _MM_HINT_T0);
		}

		size_t memoryUsage() const
		{
			return slots.capacity() * sizeof(ContactCacheSlot);
		}
	};

	using ContactCache = BasicContactCache<CacheLineAlignedVector<ContactCacheSlot>>;
	using ScratchContactCache = BasicContactCache<DynamicScratch<ContactCacheSlot>>;
}