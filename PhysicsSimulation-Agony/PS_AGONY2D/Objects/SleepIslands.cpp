#include "SleepIslands.h"

// For 'FIRST_SLEEP_ISLAND_ID' only.
#include "PS_AGONY2D/Objects/SoA/BodySoA.h"

namespace PS_AGONY2D
{
    uint32_t SleepIslands::newIslandId()
    {
        uint32_t slot;
        if (!freeSlots.empty())
        {
            slot = freeSlots.back();
            freeSlots.pop_back();
        }
        else
        {
            slot = static_cast<uint32_t>(islands.size());
            islands.emplace_back();
        }
        islands[slot].live = true;
        return slot + FIRST_SLEEP_ISLAND_ID;
    }

    void SleepIslands::addMember(uint32_t islandId, Handle body)
    {
        islands[islandId - FIRST_SLEEP_ISLAND_ID].bodies.push_back(body);
    }

    std::span<const Handle> SleepIslands::findMembers(uint32_t islandId) const noexcept
    {
        // Ids below FIRST_SLEEP_ISLAND_ID wrap and fail the bound check.
        const size_t slot = size_t(islandId) - FIRST_SLEEP_ISLAND_ID;
        if (slot >= islands.size()) [[unlikely]] return {};

        const Island& island = islands[slot];

        if (island.live)
        {
            return island.bodies;
        }
        return {};
    }

    void SleepIslands::release(uint32_t islandId)
    {
        const uint32_t slot = islandId - FIRST_SLEEP_ISLAND_ID;
        Island& island = islands[slot];
        island.bodies.clear();
        island.live = false;
        pendingFreeSlots.push_back(slot);
        wokenIds.push_back(islandId);
    }

    void SleepIslands::appendLiveIds(std::vector<uint32_t>& islandIds) const
    {
        for (size_t slot = 0; slot < islands.size(); slot++)
        {
            if (islands[slot].live)
            {
                islandIds.push_back(static_cast<uint32_t>(slot) + FIRST_SLEEP_ISLAND_ID);
            }
        }
    }

    std::span<const uint32_t> SleepIslands::takeWokenIds()
    {
        wokenIdsTaken.swap(wokenIds);
        wokenIds.clear();

        freeSlots.insert(freeSlots.end(), pendingFreeSlots.begin(), pendingFreeSlots.end());
        pendingFreeSlots.clear();
        return wokenIdsTaken;
    }

    bool SleepIslands::hasWokenIds() const noexcept
    {
        return !wokenIds.empty();
    }

    size_t SleepIslands::getMemoryUsage() const noexcept
    {
        size_t total =
            getVectorMemoryUsage(wokenIds) +
            getVectorMemoryUsage(wokenIdsTaken) +
            getVectorMemoryUsage(freeSlots) +
            getVectorMemoryUsage(pendingFreeSlots) +
            getVectorMemoryUsage(islands);

        for (const Island& island : islands)
        {
            total += getVectorMemoryUsage(island.bodies);
        }
        return total;
    }
}
