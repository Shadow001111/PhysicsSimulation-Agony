#pragma once
#include "PS_AGONY2D/Objects/SoA/BodySoA.h"
#include "PS_AGONY2D/Objects/SoA/ColliderSoA.h"

#include <span>
#include <vector>

namespace PS_AGONY2D
{
	// Static colliders modified or destroyed since the last clear (by handle). Their saved contacts are stale.
	class StaticEditTracker
	{
	public:
		// No-ops unless the owning body is Static.
		void markCollider(BodySoA& bodies, ColliderSoA& colliders, ObjectDenseIndex colliderIndex);
		void markBody(BodySoA& bodies, ColliderSoA& colliders, ObjectDenseIndex bodyIndex);

		std::span<const Handle> getColliders() const noexcept;
		void clear() noexcept;

	private:
		std::vector<Handle> editedColliders;
	};
}
