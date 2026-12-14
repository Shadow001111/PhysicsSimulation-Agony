#pragma once
#include "PS_AGONY2D/ConstraintGroup.h"
#include "PS_AGONY2D/ContainerUtilities.h"
#include "PS_AGONY2D/GroupRanges.h"
#include "PS_AGONY2D/Types/Types.h"
#include "PS_AGONY2D/HandleTable.h"

// Define all scalar SoA fields.
#define PS_AGONY_PRISMATIC_JOINT_SOA_SCALAR_FIELDS(F) \
    F(bodyIndexPair, ObjectPair) \
    F(localAnchorA, Vec2) \
    F(localAnchorB, Vec2) \
    F(localAxisA, Vec2) \
    F(referenceAngle, Real) \
    F(stiffness, Real) \
    F(damping, Real) \
    F(lowerLimit, Real) \
    F(upperLimit, Real) \
    F(enableLimit, uint8_t)

namespace PS_AGONY2D
{
    // A prismatic (slider / piston) joint. Locks relative translation between two
    // bodies to a single axis attached to body A (so the axis rotates with A), and
    // locks relative rotation, like a piston rod sliding through a cylinder.
    // Optionally limited to [lowerLimit, upperLimit] travel along the axis.
    struct PrismaticJointSoA
    {
        // localAxisA: unit axis in body A's local space; translation is locked to this axis.
        // referenceAngle: (bodyB.rotation - bodyA.rotation) captured at creation, wrapped to (-pi, pi].
        #define DECLARE_FIELD(name, type) CacheLineAlignedVector<type> name;
        PS_AGONY_PRISMATIC_JOINT_SOA_SCALAR_FIELDS(DECLARE_FIELD)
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

        ObjectDenseIndex append(ObjectDenseIndex indexA, ObjectDenseIndex indexB, Vec2 anchorA, Vec2 anchorB, Vec2 axisA, Real referenceAngle, Real stiffness, Real damping, Real lowerLimit, Real upperLimit, bool enableLimit);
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

    class PrismaticJointSoAViewer
    {
        size_t count = 0;
    public:
        #define DECLARE_VIEWER_FIELD(name, type) const type* name = nullptr;
        PS_AGONY_PRISMATIC_JOINT_SOA_SCALAR_FIELDS(DECLARE_VIEWER_FIELD)
        #undef DECLARE_VIEWER_FIELD

        PrismaticJointSoAViewer() = default;
        explicit PrismaticJointSoAViewer(const PrismaticJointSoA& data) noexcept;
        // Views only [range.begin, range.end): index 0 is range.begin.
        PrismaticJointSoAViewer(const PrismaticJointSoA& data, IndexRange range) noexcept;

        size_t getCount() const noexcept { return count; }
    };
}
