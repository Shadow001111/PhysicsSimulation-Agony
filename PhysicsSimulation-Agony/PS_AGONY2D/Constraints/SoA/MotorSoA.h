#pragma once
#include "PS_AGONY2D/ContainerUtilities.h"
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
        GroupRanges<ConstraintGroup> groups;

        // Set when the Active range changed (content, order or body layout). Consumed by the solver's prepare.
        bool wasSoAChanged = false;

        IndexRange range(ConstraintGroup group) const noexcept { return groups.range(group, getCount()); }
        IndexRange liveRange() const noexcept { return groups.liveRange(); }
        ConstraintGroup groupOf(ObjectDenseIndex index) const noexcept { return groups.groupOf(index); }

        bool inGroup(ObjectDenseIndex index, ConstraintGroup group) const noexcept
        {
            const IndexRange groupRange = range(group);
            return index - groupRange.begin < groupRange.size();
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