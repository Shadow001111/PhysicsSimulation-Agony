#pragma once
#include "PS_AGONY2D/Objects/AllObjectSoA.h"
#include "PS_AGONY2D/Types/Material.h"

#include <cmath>
#include <cstdint>
#include <span>

// Helpers shared by the SceneEditor source files.
namespace PS_AGONY2D::ObjectHelpers
{
	inline Real inverseOrZero(Real value)
	{
		return value > Real(0) ? Real(1) / value : Real(0);
	}

	inline void refreshComOffset(const BodySoA& bodies, ColliderSoA& colliders, DenseIndex colliderIndex)
	{
		const DenseIndex bodyIndex = colliders.bodyIndex[colliderIndex];
		colliders.comOffset[colliderIndex] = colliders.localOffset[colliderIndex] - bodies.localCenterOfMass[bodyIndex];
	}

	inline void setColliderExtents(ColliderSoA& colliders, DenseIndex colliderIndex, Real minExtent, Real maxExtent)
	{
		colliders.minExtent[colliderIndex] = minExtent;
		colliders.maxExtent[colliderIndex] = maxExtent;
	}

	// Farthest distance of the collider from the body's center of mass.
	inline Real colliderReach(const ColliderSoA& colliders, DenseIndex colliderIndex)
	{
		const auto [x, y] = colliders.comOffset[colliderIndex];
		return std::sqrt(x * x + y * y) + colliders.maxExtent[colliderIndex];
	}

	inline void refreshBoundRadius(BodySoA& bodies, const ColliderSoA& colliders, DenseIndex bodyIndex)
	{
		Real radius = 0;
		for (const DenseIndex colliderIndex : bodies.colliderIndices[bodyIndex])
		{
			radius = std::fmax(radius, colliderReach(colliders, colliderIndex));
		}
		bodies.boundRadius[bodyIndex] = radius;
	}
}
