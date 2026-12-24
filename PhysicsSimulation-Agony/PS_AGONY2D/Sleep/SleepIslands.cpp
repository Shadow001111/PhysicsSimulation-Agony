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
        return slot + FIRST_SLEEP_ISLAND_ID;
    }

    void SleepIslands::addMember(uint32_t islandId, Handle body)
    {
        islands[islandId - FIRST_SLEEP_ISLAND_ID].push_back(body);
    }

    std::span<const Handle> SleepIslands::findMembers(uint32_t islandId) const noexcept
    {
        // Ids below FIRST_SLEEP_ISLAND_ID wrap and fail the bound check.
        const size_t slot = size_t(islandId) - FIRST_SLEEP_ISLAND_ID;
        if (slot >= islands.size()) [[unlikely]] return {};

        return islands[slot];
    }

    void SleepIslands::release(uint32_t islandId)
    {
        islands[islandId - FIRST_SLEEP_ISLAND_ID].clear();
        wokenIds.push_back(islandId);
    }

    void SleepIslands::appendLiveIds(std::vector<uint32_t>& islandIds) const
    {
        for (size_t slot = 0; slot < islands.size(); slot++)
        {
            if (!islands[slot].empty())
            {
                islandIds.push_back(static_cast<uint32_t>(slot) + FIRST_SLEEP_ISLAND_ID);
            }
        }
    }

    std::span<const uint32_t> SleepIslands::takeWokenIds()
    {
        wokenIdsTaken.swap(wokenIds);
        wokenIds.clear();

        for (const uint32_t islandId : wokenIdsTaken)
        {
            freeSlots.push_back(islandId - FIRST_SLEEP_ISLAND_ID);
        }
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
            getVectorMemoryUsage(islands);

        for (const CacheLineAlignedVector<Handle>& members : islands)
        {
            total += getVectorMemoryUsage(members);
        }
        return total;
    }
}