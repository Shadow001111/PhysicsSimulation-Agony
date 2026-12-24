#pragma once
#include "Common/ContainerUtilities.h"
#include "Common/HandleTable.h"
#include "Common/Objects/BodyGroup.h"
#include "Common/Types/BodyAttachment.h"
#include "Common/Types/Dense.h"
#include "Common/Types/FloatingPoint.h"
#include "Common/Types/GroupRanges.h"

#include <cstdint>
#include <vector>

#define PS_AGONY_BODY_SOA_BASE_SCALAR_FIELDS(F) \
    F(mass, Real) \
    F(invMass, Real) \
    F(boundRadius, Real) \
    F(sleepingTimer, float) \
    F(islandId, uint32_t) \
    F(sleepIslandId, uint32_t)

#define PS_AGONY_BODY_SOA_BASE_VECTOR_FIELDS(F) \
    F(attachments, BodyAttachment) \
    F(colliderIndices, DenseIndex)

namespace PS_AGONY_COMMON
{
	// Dimension independent part of the body storage.
	class BodySoABase
	{
	public:
		#define DECLARE_FIELD(name, type) CacheLineAlignedVector<type> name;
		PS_AGONY_BODY_SOA_BASE_SCALAR_FIELDS(DECLARE_FIELD)
		#undef DECLARE_FIELD

		#define DECLARE_VECTOR_FIELD(name, innerType) CacheLineAlignedVector<std::vector<innerType>> name;
		PS_AGONY_BODY_SOA_BASE_VECTOR_FIELDS(DECLARE_VECTOR_FIELD)
		#undef DECLARE_VECTOR_FIELD

		HandleTable handles;

		// Changed by ObjectStorage only.
		GroupRanges<BodyGroup> groups;
	public:
		IndexRange range(BodyGroup group) const noexcept { return groups.range(group, getCount()); }
		IndexRange liveRange() const noexcept { return groups.liveRange(); }
		BodyGroup groupOf(DenseIndex index) const noexcept { return groups.groupOf(index); }

		bool inGroup(DenseIndex index, BodyGroup group) const noexcept
		{
			const IndexRange groupRange = range(group);
			return index - groupRange.begin < groupRange.size();
		}

		void addAttachment(DenseIndex bodyIndex, ConstraintTypeId type, DenseIndex objectIndex);
		void removeAttachment(DenseIndex bodyIndex, ConstraintTypeId type, DenseIndex objectIndex);
		// In place (position in the list is kept). No-op if not found.
		void replaceAttachment(DenseIndex bodyIndex, ConstraintTypeId type, DenseIndex oldObjectIndex, DenseIndex newObjectIndex);

		void addCollider(DenseIndex bodyIndex, DenseIndex colliderIndex);
		void removeCollider(DenseIndex bodyIndex, DenseIndex colliderIndex);

		bool isValid(Handle handle) const noexcept { return handles.isValid(handle); }
		DenseIndex indexOf(Handle handle) const noexcept { return handles.indexOf(handle); }
		DenseIndex indexOfUnchecked(Handle handle) const noexcept { return handles.indexOfUnchecked(handle); }
		Handle handleAtUnchecked(DenseIndex index) const noexcept { return handles.handleAtUnchecked(index); }

		size_t getCount() const noexcept { return islandId.size(); }
	protected:
		void appendBase(Real bodyMass, Real inverseMass);
		void swapBase(DenseIndex indexA, DenseIndex indexB);
		void popBackBase();
		size_t getBaseMemoryUsage() const noexcept;
	};

	class BodySoABaseViewer
	{
		size_t count = 0;
	public:
		#define DECLARE_VIEWER_FIELD(name, type) const type* name = nullptr;
		PS_AGONY_BODY_SOA_BASE_SCALAR_FIELDS(DECLARE_VIEWER_FIELD)
		#undef DECLARE_VIEWER_FIELD

		#define DECLARE_VIEWER_VECTOR_FIELD(name, innerType) const std::vector<innerType>* name = nullptr;
		PS_AGONY_BODY_SOA_BASE_VECTOR_FIELDS(DECLARE_VIEWER_VECTOR_FIELD)
		#undef DECLARE_VIEWER_VECTOR_FIELD

		BodySoABaseViewer() = default;
		explicit BodySoABaseViewer(const BodySoABase& data) noexcept;

		size_t getCount() const noexcept { return count; }
	};
}
