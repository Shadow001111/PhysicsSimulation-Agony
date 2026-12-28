#pragma once
#include "Common/HandleTable.h"
#include "Common/ContainerUtilities.h"
#include "Common/Types/FloatingPoint.h"
#include "Common/Constraints/ConstraintGroup.h"

// Define all scalar SoA fields.
#define PS_AGONY_REVOLUTE_JOINT_SOA_SCALAR_FIELDS(F) \
	F(bodyIndexPair, DensePair) \
	F(localAnchorA, Vec3) \
	F(localAnchorB, Vec3) \
	F(localAxisA, Vec3) \
	F(localAxisB, Vec3) \
	F(stiffness, Real) \
	F(damping, Real)

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	// Revolute (hinge) joint: pins the two anchors together and keeps the two axes aligned,
	// leaving only rotation about that axis free.
	struct RevoluteJointSoA
	{
		#define DECLARE_FIELD(name, type) CacheLineAlignedVector<type> name;
		PS_AGONY_REVOLUTE_JOINT_SOA_SCALAR_FIELDS(DECLARE_FIELD)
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

		DenseIndex append(DenseIndex bodyIndexA, DenseIndex bodyIndexB, const Vec3& anchorA, const Vec3& anchorB, const Vec3& axisA, const Vec3& axisB, Real jointStiffness, Real jointDamping);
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
