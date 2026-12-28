#pragma once
#include "Common/HandleTable.h"
#include "Common/ContainerUtilities.h"
#include "Common/Types/FloatingPoint.h"
#include "Common/Constraints/ConstraintGroup.h"

// Define all scalar SoA fields.
#define PS_AGONY_MOTOR_SOA_SCALAR_FIELDS(F) \
	F(bodyIndexPair, DensePair) \
	F(localAxisA, Vec3) \
	F(targetSpeed, Real) \
	F(maxTorque, Real)

// Fields written by the solver through the viewer.
#define PS_AGONY_MOTOR_SOA_MUTABLE_FIELDS(F) \
	F(accumulatedImpulse, Real)

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	// Angular motor between two bodies: drives the angular velocity of body B relative to body A,
	// about an axis attached to body A, toward targetSpeed. Torque limited by maxTorque.
	// accumulatedImpulse is persistent (warm-starting) and written by the solver.
	struct MotorSoA
	{
		#define DECLARE_FIELD(name, type) CacheLineAlignedVector<type> name;
		PS_AGONY_MOTOR_SOA_SCALAR_FIELDS(DECLARE_FIELD)
		PS_AGONY_MOTOR_SOA_MUTABLE_FIELDS(DECLARE_FIELD)
		#undef DECLARE_FIELD

		HandleTable handles;

		// Changed by ConstraintStorage only.
		GroupRanges<ConstraintGroup> groups;

		// Set when the Active range changed (content, order or body layout). Consumed by the solver's prepare.
		bool wasSoAChanged = false;

		IndexRange range(ConstraintGroup group) const noexcept { return groups.range(group, getCount()); }
		IndexRange liveRange() const noexcept { return groups.liveRange(); }
		ConstraintGroup groupOf(DenseIndex index) const noexcept { return groups.groupOf(index); }

		bool inGroup(DenseIndex index, ConstraintGroup group) const noexcept
		{
			const IndexRange groupRange = range(group);
			return index - groupRange.begin < groupRange.size();
		}

		DenseIndex append(DenseIndex bodyIndexA, DenseIndex bodyIndexB, const Vec3& axisA, Real speed, Real torqueLimit);
		// Swaps two joints in every field (handles included). Does not touch groups or attachments.
		void swap(DenseIndex indexA, DenseIndex indexB);
		void popBack();

		bool isValid(Handle handle) const noexcept { return handles.isValid(handle); }
		DenseIndex indexOf(Handle handle) const noexcept { return handles.indexOf(handle); }
		DenseIndex indexOfUnchecked(Handle handle) const noexcept { return handles.indexOfUnchecked(handle); }
		Handle handleAtUnchecked(DenseIndex index) const noexcept { return handles.handleAtUnchecked(index); }

		size_t getCount() const noexcept { return bodyIndexPair.size(); }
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
