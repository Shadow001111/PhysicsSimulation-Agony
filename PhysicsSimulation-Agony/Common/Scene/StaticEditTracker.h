#pragma once
#include "Common/ContainerUtilities.h"
#include "Common/HandleTable.h"
#include "Common/Types/Dense.h"

#include <span>
#include <vector>

namespace PS_AGONY_COMMON
{
	// Static colliders modified or destroyed since the last clear (by handle). Their saved contacts are stale.
	class StaticEditTracker
	{
		CacheLineAlignedVector<Handle> editedColliders;
	public:
		struct BodyContext
		{
			IndexRange staticRange;

			const std::vector<DenseIndex>* colliderIndicesPtr;
			const DenseIndex* bodyIndexPtr;
			const HandleTable& colliderHandles;

			BodyContext(
				IndexRange staticRange,
				const std::vector<DenseIndex>* colliderIndicesPtr,
				const DenseIndex* bodyIndexPtr,
				const HandleTable& colliderHandles
			) :
				staticRange(staticRange),
				colliderIndicesPtr(colliderIndicesPtr),
				bodyIndexPtr(bodyIndexPtr),
				colliderHandles(colliderHandles)
			{}

			bool isStatic(DenseIndex bodyIndex) const noexcept
			{
				return bodyIndex - staticRange.begin < staticRange.size();
			}
		};

		// No-ops unless the owning body is Static.
		void markCollider(const BodyContext& context, DenseIndex colliderIndex);
		void markBody(const BodyContext& context, DenseIndex bodyIndex);

		std::span<const Handle> getColliders() const noexcept;
		void clear() noexcept;
	};
}
