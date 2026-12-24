#pragma once
#include "Common/Types/Dense.h"

#include <cstddef>
#include <cstdint>

namespace PS_AGONY_COMMON
{
    // Group boundaries of a dense array. starts[g] .. starts[g + 1] is group g; Unused is starts[Unused] .. count.
    // Group is a zero-based enum with step operators, ending with Unused.
    template<class Group>
    struct GroupRanges
    {
        static constexpr size_t UNUSED_INDEX = size_t(Group::Unused);

        uint32_t starts[UNUSED_INDEX + 1]{};

        IndexRange range(Group group, size_t count) const noexcept
        {
            const size_t index = static_cast<size_t>(group);
            if (index < UNUSED_INDEX) [[likely]]
            {
                return { starts[index], starts[index + 1] };
            }
            return { starts[UNUSED_INDEX], static_cast<DenseIndex>(count) };
        }

        IndexRange liveRange() const noexcept
        {
            return { 0, starts[UNUSED_INDEX] };
        }

        Group groupOf(DenseIndex index) const noexcept
        {
            for (size_t i = 0; i < UNUSED_INDEX; i++)
            {
                if (index < starts[i + 1]) return static_cast<Group>(i);
            }
            return Group::Unused;
        }
    };

    // Moves an entry to the target group with boundary swaps and returns its new index.
    // 'swapEntries(a, b)' must swap two dense entries. Only one entry may be Unused at a time.
    template<class Group, class SwapFunction>
    DenseIndex moveInGroups(GroupRanges<Group>& groups, DenseIndex index, Group targetGroup, SwapFunction&& swapEntries)
    {
        uint32_t* const starts = groups.starts;
        Group currentGroup = groups.groupOf(index);

        while (currentGroup != targetGroup)
        {
            if (currentGroup < targetGroup)
            {
                const DenseIndex last = starts[size_t(currentGroup + 1)] - 1;
                swapEntries(index, last);
                index = last;
                starts[size_t(++currentGroup)]--;
            }
            else
            {
                const DenseIndex first = starts[size_t(currentGroup)];
                swapEntries(index, first);
                index = first;
                starts[size_t(currentGroup--)]++;
            }
        }
        return index;
    }
}
