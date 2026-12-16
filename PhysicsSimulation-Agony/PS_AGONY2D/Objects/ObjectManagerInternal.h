#pragma once
#include "PS_AGONY2D/Objects/AllObjectSoA.h"
#include "PS_AGONY2D/Types/Types.h"
#include "PS_AGONY2D/Types/Material.h"

#include <cmath>
#include <cstdint>
#include <vector>

// Helpers shared by the ObjectManager source files.
namespace PS_AGONY2D::Internal
{
	inline Real inverseOrZero(Real value)
	{
		return value > Real(0) ? Real(1) / value : Real(0);
	}

	inline MaterialIndex validMaterialIndex(const std::vector<Material>& materials, uint32_t materialIndex)
	{
		return materialIndex < materials.size() ? static_cast<MaterialIndex>(materialIndex) : MaterialIndex(0);
	}

	inline void refreshComOffset(const BodySoA& bodies, ColliderSoA& colliders, ObjectDenseIndex colliderIndex)
	{
		const ObjectDenseIndex bodyIndex = colliders.bodyIndex[colliderIndex];
		colliders.comOffsetX[colliderIndex] = colliders.localOffsetX[colliderIndex] - bodies.localCenterOfMassX[bodyIndex];
		colliders.comOffsetY[colliderIndex] = colliders.localOffsetY[colliderIndex] - bodies.localCenterOfMassY[bodyIndex];
	}

	inline void setColliderExtents(ColliderSoA& colliders, ObjectDenseIndex colliderIndex, Real minExtent, Real maxExtent)
	{
		colliders.minExtent[colliderIndex] = minExtent;
		colliders.maxExtent[colliderIndex] = maxExtent;
	}

	// Farthest distance of the collider from the body's center of mass.
	inline Real colliderReach(const ColliderSoA& colliders, ObjectDenseIndex colliderIndex)
	{
		const Real x = colliders.comOffsetX[colliderIndex];
		const Real y = colliders.comOffsetY[colliderIndex];
		return std::sqrt(x * x + y * y) + colliders.maxExtent[colliderIndex];
	}

	inline void refreshBoundRadius(BodySoA& bodies, const ColliderSoA& colliders, ObjectDenseIndex bodyIndex)
	{
		Real radius = 0;
		for (const ObjectDenseIndex colliderIndex : bodies.colliderIndices[bodyIndex])
		{
			radius = std::fmax(radius, colliderReach(colliders, colliderIndex));
		}
		bodies.boundRadius[bodyIndex] = radius;
	}
}
