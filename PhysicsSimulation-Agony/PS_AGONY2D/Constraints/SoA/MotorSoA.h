#pragma once
#include "PS_AGONY2D/ContainerUtilities.h"
#include "PS_AGONY2D/GroupRanges.h"
#include "PS_AGONY2D/Types/Types.h"
#include "PS_AGONY2D/HandleTable.h"
#include "PS_AGONY2D/Constraints/ConstraintGroup.h"

// Define all scalar SoA fields.
#define PS_AGONY_MOTOR_SOA_SCALAR_FIELDS(F) \
    F(bodyIndex, ObjectDenseIndex) \
    F(targetSpeed, Real) \
    F(maxTorque, Real)

// Fields written by the solver through the viewer.
#define PS_AGONY_MOTOR_SOA_MUTABLE_FIELDS(F) \
    F(accumulatedImpulse, Real)

namespace PS_AGONY2D
{
    // Single-body angular motor: drives angular velocity toward targetSpeed, torque limited by maxTorque.
    struct MotorSoA
    {
        // accumulatedImpulse is persistent (warm-starting) and written by the solver.
        #define DECLARE_FIELD(name, type) CacheLineAlignedVector<type> name;
        PS_AGONY_MOTOR_SOA_SCALAR_FIELDS(DECLARE_FIELD)
        PS_AGONY_MOTOR_SOA_MUTABLE_FIELDS(DECLARE_FIELD)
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

        ObjectDenseIndex append(ObjectDenseIndex index, Real speed, Real torqueLimit);
        // Swaps two entries in every field (handles included).
        void swap(ObjectDenseIndex a, ObjectDenseIndex b);
        void popBack();

        bool isValid(Handle h) const noexcept { return handles.isValid(h); }
        uint32_t indexOf(Handle h) const noexcept { return handles.indexOf(h); }
        uint32_t indexOfUnchecked(Handle h) const noexcept { return handles.indexOfUnchecked(h); }
        Handle handleAtUnchecked(size_t index) const noexcept { return handles.handleAtUnchecked(index); }

        size_t getCount() const noexcept { return bodyIndex.size(); }
        size_t getMemoryUsage() const noexcept;
    };

    class MotorSoAViewer
    {
        size_t count = 0;
    public:
        #define DECLARE_VIEWER_FIELD(name, type) const type* name = nullptr;
        PS_AGONY_MOTOR_SOA_SCALAR_FIELDS(DECLARE_VIEWER_FIELD)
        #undef DECLARE_VIEWER_FIELD

        #define DECLARE_VIEWER_MUTABLE_FIELD(name, type) type* name = nullptr;
        PS_AGONY_MOTOR_SOA_MUTABLE_FIELDS(DECLARE_VIEWER_MUTABLE_FIELD)
        #undef DECLARE_VIEWER_MUTABLE_FIELD

        MotorSoAViewer() = default;
        explicit MotorSoAViewer(const MotorSoA& data) noexcept;
        // Views only [range.begin, range.end): index 0 is range.begin.
        MotorSoAViewer(const MotorSoA& data, IndexRange range) noexcept;

        size_t getCount() const noexcept { return count; }
    };
}