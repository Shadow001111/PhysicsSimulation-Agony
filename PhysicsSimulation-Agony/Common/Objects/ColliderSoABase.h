#pragma once
#include "Common/ContainerUtilities.h"
#include "Common/HandleTable.h"
#include "Common/Objects/BodyGroup.h"
#include "Common/Types/ColliderShapeTypeId.h"
#include "Common/Types/CollisionCallback.h"
#include "Common/Types/Dense.h"
#include "Common/Types/FloatingPoint.h"
#include "Common/Types/GroupRanges.h"

#define PS_AGONY_COLLIDER_SOA_BASE_SCALAR_FIELDS(F) \
	F(bodyIndex, DenseIndex) \
	F(materialIndex, MaterialIndex) \
	F(shapeType, ColliderShapeTypeId) \
	F(shapeIndex, DenseIndex) \
	F(minExtent, Real) \
	F(maxExtent, Real) \
	F(callbackId, CollisionCallbackIndex) \
	F(eventThreshold, Real)

namespace PS_AGONY_COMMON
{
	// Dimension independent part of the collider storage.
	class ColliderSoABase
	{
	public:
		#define DECLARE_FIELD(name, type) CacheLineAlignedVector<type> name;
		PS_AGONY_COLLIDER_SOA_BASE_SCALAR_FIELDS(DECLARE_FIELD)
		#undef DECLARE_FIELD

		HandleTable handles;

		// Dense order follows BodyGroup of the owner body. Changed by ObjectStorage group moves only.
		GroupRanges<BodyGroup> groups;
	public:
		IndexRange range(BodyGroup group) const noexcept { return groups.range(group, getCount()); }
		IndexRange liveRange() const noexcept { return groups.liveRange(); }

		bool isValid(Handle handle) const noexcept { return handles.isValid(handle); }
		DenseIndex indexOf(Handle handle) const noexcept { return handles.indexOf(handle); }
		DenseIndex indexOfUnchecked(Handle handle) const noexcept { return handles.indexOfUnchecked(handle); }
		Handle handleAtUnchecked(DenseIndex index) const noexcept { return handles.handleAtUnchecked(index); }

		size_t getCount() const noexcept { return bodyIndex.size(); }
	protected:
		void appendBase(DenseIndex ownerBodyIndex, MaterialIndex material, ColliderShapeTypeId ownedShapeType, DenseIndex ownedShapeIndex);
		void swapBase(DenseIndex indexA, DenseIndex indexB);
		void popBackBase();
		size_t getBaseMemoryUsage() const noexcept;
	};

	class ColliderSoABaseViewer
	{
		size_t count = 0;
	public:
		#define DECLARE_VIEWER_FIELD(name, type) const type* name = nullptr;
		PS_AGONY_COLLIDER_SOA_BASE_SCALAR_FIELDS(DECLARE_VIEWER_FIELD)
		#undef DECLARE_VIEWER_FIELD

		const HandleTable* handles = nullptr;

		ColliderSoABaseViewer() = default;
		explicit ColliderSoABaseViewer(const ColliderSoABase& data) noexcept;

		size_t getCount() const noexcept { return count; }
	};
}
