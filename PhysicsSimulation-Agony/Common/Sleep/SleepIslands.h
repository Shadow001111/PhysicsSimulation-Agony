#pragma once
#include "Common/HandleTable.h"

#include <cstdint>
#include <span>
#include <vector>

namespace PS_AGONY_COMMON
{
	// Membership and id lifetime of sleeping islands. Does not move bodies.
	class SleepIslands
	{
		// Members by handle (dense indices move), indexed by islandId - FIRST_SLEEP_ISLAND_ID. An island is live when it has members.
		CacheLineAlignedVector<CacheLineAlignedVector<Handle>> islands;
		CacheLineAlignedVector<uint32_t> freeSlots;
		CacheLineAlignedVector<uint32_t> wokenIds;
		CacheLineAlignedVector<uint32_t> wokenIdsTaken;
	public:
		// Unique among live sleeping islands (id = pool slot + 2, recycled after the wake is drained). Never 0 or 1.
		// The island must receive a member before the next call.
		uint32_t newIslandId();

		void addMember(uint32_t islandId, Handle body);

		// Empty if the island is not live.
		std::span<const Handle> findMembers(uint32_t islandId) const noexcept;

		// Marks a live island as woken. Its id is reusable after takeWokenIds.
		void release(uint32_t islandId);

		void appendLiveIds(std::vector<uint32_t>& islandIds) const;

		// Island ids woken since the last call, in wake order. Also releases the ids for reuse, so the caller must
		// consume the list (clear the island's stored data) before the next sleep pass. Reused by the next call.
		std::span<const uint32_t> takeWokenIds();

		bool hasWokenIds() const noexcept;

		size_t getMemoryUsage() const noexcept;
	};
}