#pragma once
#include "PS_AGONY2D/ConstraintGroup.h"
#include "PS_AGONY2D/ContainerUtilities.h"
#include "PS_AGONY2D/GroupRanges.h"
#include "PS_AGONY2D/Types/Types.h"
#include "PS_AGONY2D/HandleTable.h"

// Define all scalar SoA fields.
#define PS_AGONY_REVOLUTE_JOINT_SOA_SCALAR_FIELDS(F) \
    F(bodyIndexPair, ObjectPair) \
    F(localAnchorA, Vec2) \
    F(localAnchorB, Vec2) \
    F(stiffness, Real) \
    F(damping, Real)

namespace PS_AGONY2D
{
    // Revolute joint: pins localAnchorA (on bodyA) to localAnchorB (on bodyB) together,
    // leaving rotation free.
    struct RevoluteJointSoA
    {
        #define DECLARE_FIELD(name, type) CacheLineAlignedVector<type> name;
        PS_AGONY_REVOLUTE_JOINT_SOA_SCALAR_FIELDS(DECLARE_FIELD)
        #undef DECLARE_FIELD

        HandleTable handles;

        // Changed by ObjectManager::moveConstraintToGroup only.
        uint32_t groupStarts[size_t(ConstraintGroup::Unused) + 1]{};

        // Set when the Active range changed (content, order or body layout). Consumed by the solver's prepare.
        bool wasSoAChanged = false;

        IndexRange range(ConstraintGroup group) const noexcept
        {
            const size_t index = static_cast<size_t>(group);
            if (index < size_t(ConstraintGroup::Unused)) [[likely]]
            {
                return { groupStarts[index], groupStarts[index + 1] };
            }
            return { groupStarts[size_t(ConstraintGroup::Unused)], static_cast<ObjectDenseIndex>(getCount()) };
        }

        IndexRange liveRange() const noexcept
        {
            return { 0, groupStarts[size_t(ConstraintGroup::Unused)] };
        }

        bool inGroup(ObjectDenseIndex index, ConstraintGroup group) const noexcept
        {
            const IndexRange r = range(group);
            return index - r.begin < r.size();
        }

        ConstraintGroup groupOf(ObjectDenseIndex index) const noexcept
        {
            for (size_t i = 0; i < size_t(ConstraintGroup::Unused); i++)
            {
                if (index >= groupStarts[i] && index < groupStarts[i + 1])
                {
                    return static_cast<ConstraintGroup>(i);
                }
            }
            return ConstraintGroup::Unused;
        }

        ObjectDenseIndex append(ObjectDenseIndex indexA, ObjectDenseIndex indexB, Vec2 anchorA, Vec2 anchorB, Real stiffness, Real damping);
        // Swaps two entries in every field (handles included). Does not touch groups or attachments.
        void swap(ObjectDenseIndex a, ObjectDenseIndex b);
        void popBack();
        bool isValid(Handle h) const noexcept { return handles.isValid(h); }
        uint32_t indexOf(Handle h) const noexcept { return handles.indexOf(h); }
        uint32_t indexOfUnchecked(Handle h) const noexcept { return handles.indexOfUnchecked(h); }
        Handle handleAt(size_t index) const noexcept { return handles.handleAt(index); }

        size_t getCount() const noexcept { return bodyIndexPair.size(); }
        size_t getMemoryUsage() const noexcept;
    };

    class RevoluteJointSoAViewer
    {
        size_t count = 0;
    public:
        #define DECLARE_VIEWER_FIELD(name, type) const type* name = nullptr;
        PS_AGONY_REVOLUTE_JOINT_SOA_SCALAR_FIELDS(DECLARE_VIEWER_FIELD)
        #undef DECLARE_VIEWER_FIELD

        RevoluteJointSoAViewer() = default;
        explicit RevoluteJointSoAViewer(const RevoluteJointSoA& data) noexcept;
        // Views only [range.begin, range.end): index 0 is range.begin.
        RevoluteJointSoAViewer(const RevoluteJointSoA& data, IndexRange range) noexcept;

        size_t getCount() const noexcept { return count; }
    };
}
