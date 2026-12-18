#pragma once
#include "PS_AGONY2D/HandleTable.h"

#include <cstdint>
#include <span>

namespace PS_AGONY2D
{
	// Membership and id lifetime of sleeping islands. Does not move bodies.
	class SleepIslands
	{
		struct Island
		{
			CacheLineAlignedVector<Handle> bodies; // Members, by handle (dense indices move).
			bool live = false;
		};

		CacheLineAlignedVector<Island> islands; // Indexed by islandId - FIRST_SLEEP_ISLAND_ID.
		CacheLineAlignedVector<uint32_t> freeSlots;
		CacheLineAlignedVector<uint32_t> pendingFreeSlots; // Woken, released by takeWokenIds.
		CacheLineAlignedVector<uint32_t> wokenIds;
		CacheLineAlignedVector<uint32_t> wokenIdsTaken;
	public:
		// Unique among live sleeping islands (id = pool slot + 2, recycled after the wake is drained). Never 0 or 1.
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
