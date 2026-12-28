#pragma once
#include "Common/HandleTable.h"
#include "Common/ContainerUtilities.h"
#include "Common/Types/FloatingPoint.h"
#include "Common/Constraints/ConstraintGroup.h"

// Define all scalar SoA fields.
#define PS_AGONY_SPHERICAL_JOINT_SOA_SCALAR_FIELDS(F) \
	F(bodyIndexPair, DensePair) \
	F(localAnchorA, Vec3) \
	F(localAnchorB, Vec3) \
	F(stiffness, Real) \
	F(damping, Real)

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	// Spherical (ball) joint: pins localAnchorA (on body A) to localAnchorB (on body B), leaving rotation free.
	struct SphericalJointSoA
	{
		#define DECLARE_FIELD(name, type) CacheLineAlignedVector<type> name;
		PS_AGONY_SPHERICAL_JOINT_SOA_SCALAR_FIELDS(DECLARE_FIELD)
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

		DenseIndex append(DenseIndex bodyIndexA, DenseIndex bodyIndexB, const Vec3& anchorA, const Vec3& anchorB, Real jointStiffness, Real jointDamping);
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

	class SphericalJointSoAViewer
	{
		size_t count = 0;
	public:
		#define DECLARE_VIEWER_FIELD(name, type) const type* name = nullptr;
		PS_AGONY_SPHERICAL_JOINT_SOA_SCALAR_FIELDS(DECLARE_VIEWER_FIELD)
		#undef DECLARE_VIEWER_FIELD

		SphericalJointSoAViewer() = default;
		explicit SphericalJointSoAViewer(const SphericalJointSoA& data) noexcept;
		// Views only [range.begin, range.end): index 0 is range.begin.
		SphericalJointSoAViewer(const SphericalJointSoA& data, IndexRange range) noexcept;

		size_t getCount() const noexcept { return count; }
	};
}
