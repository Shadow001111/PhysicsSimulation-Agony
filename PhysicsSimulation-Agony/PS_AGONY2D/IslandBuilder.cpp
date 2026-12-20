#include "IslandBuilder.h"

#include "Ecstasy/Core/Portability.h"

#include <algorithm>
#include <iostream>

namespace PS_AGONY2D
{
    void IslandBuilder::setScratchPool(ScratchPool& scratchPool)
    {
        scratchPoolPtr = &scratchPool;
    }

    void IslandBuilder::reset(BodySoA& bodies)
    {
        if (!scratchPoolPtr) [[unlikely]]
        {
            std::cerr << "[IslandBuilder][reset]: 'scratchPoolPtr' is null.\n";
            return;
        }

        dynamicRange = bodies.range(BodyGroup::Dynamic);

        uint32_t* ECSTASY_RESTRICT islandIdPtr = bodies.islandId.data();
        std::fill(islandIdPtr, islandIdPtr + dynamicRange.begin, NO_ISLAND);

        // parentArray[i] >= 0: parent index. parentArray[i] < 0: root, -parentArray[i] is the set size.
        parentArray = scratchPoolPtr->acquire<int32_t>(dynamicRange.size());
        std::fill_n(parentArray.data(), dynamicRange.size(), -1);
    }

    void IslandBuilder::step(std::span<const ObjectPair> edges) noexcept
    {
        const uint32_t count = dynamicRange.size();
        for (const ObjectPair& edge : edges)
        {
            const uint32_t a = edge.a - dynamicRange.begin;
            const uint32_t b = edge.b - dynamicRange.begin;
            // Unsigned wrap rejects indices below dynBegin as well.
            if (a >= count || b >= count)
                continue;
            unite(a, b);
        }
    }

    void IslandBuilder::finalize(BodySoA& bodies)
    {
        if (!scratchPoolPtr) [[unlikely]]
        {
            std::cerr << "[IslandBuilder][finalize]: 'scratchPoolPtr' is null.\n";
            return;
        }

        const uint32_t count = dynamicRange.size();

        // Pass 1: number roots in index order, store their sizes in startArray.
        startArray = scratchPoolPtr->acquire<uint32_t>(count + 1);
        rootToId = scratchPoolPtr->acquire<uint32_t>(count);
        membersArray = scratchPoolPtr->acquire<uint32_t>(count);

        uint32_t* ECSTASY_RESTRICT islandIdPtr = bodies.islandId.data() + dynamicRange.begin;
        const int32_t* ECSTASY_RESTRICT parentArrayPtr = parentArray.data();
        uint32_t* ECSTASY_RESTRICT startArrayPtr = startArray.data();
        uint32_t* ECSTASY_RESTRICT rootToIdPtr = rootToId.data();
        uint32_t* ECSTASY_RESTRICT membersArrayPtr = membersArray.data();

        uint32_t k = 0;
        for (uint32_t i = 0; i < count; i++)
        {
            if (parentArrayPtr[i] < 0)
            {
                startArrayPtr[k] = static_cast<uint32_t>(-parentArrayPtr[i]);
                rootToIdPtr[i] = k++;
            }
        }

        // Exclusive prefix sum.
        uint32_t sum = 0;
        for (uint32_t j = 0; j < k; j++)
        {
            const uint32_t s = startArrayPtr[j];
            startArrayPtr[j] = sum;
            sum += s;
        }
        startArrayPtr[k] = sum;

        // Pass 2: scatter (counting sort). startArray[id] is used as a cursor.
        for (uint32_t i = 0; i < count; i++)
        {
            const uint32_t id = rootToIdPtr[find(i)];
            islandIdPtr[i] = id;
            membersArrayPtr[startArrayPtr[id]++] = i + dynamicRange.begin;
        }

        // Cursors now hold island ends; shift back to starts.
        for (uint32_t j = k; j > 0; --j)
            startArrayPtr[j] = startArrayPtr[j - 1];
        startArrayPtr[0] = 0;

        islandCount = k;

        scratchPoolPtr->giveBack(parentArray);
        scratchPoolPtr->giveBack(rootToId);
        scratchPoolPtr->giveBack(startArray);
        scratchPoolPtr->giveBack(membersArray);
    }

    uint32_t IslandBuilder::find(uint32_t x) noexcept
    {
        int32_t* parentArrayPtr = parentArray.data();
        while (parentArrayPtr[x] >= 0)
        {
            const uint32_t parent = static_cast<uint32_t>(parentArrayPtr[x]);
            const int32_t grandparent = parentArrayPtr[parent];
            if (grandparent < 0) return parent;
            parentArrayPtr[x] = grandparent;
            x = static_cast<uint32_t>(grandparent);
        }
        return x;
    }

    void IslandBuilder::unite(uint32_t a, uint32_t b) noexcept
    {
        uint32_t rootA = find(a);
        uint32_t rootB = find(b);
        if (rootA == rootB) return;
        // More negative = larger set. Attach smaller under larger.

        int32_t* parentArrayPtr = parentArray.data();
        
        if (parentArrayPtr[rootA] > parentArrayPtr[rootB])
            std::swap(rootA, rootB);

        parentArrayPtr[rootA] += parentArrayPtr[rootB];
        parentArrayPtr[rootB] = static_cast<int32_t>(rootA);
    }
}