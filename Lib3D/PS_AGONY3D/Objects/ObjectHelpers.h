#pragma once
#include "PS_AGONY3D/Objects/AllObjectSoA.h"

#include <cmath>

// Helpers shared by the SceneEditor source files.
namespace PS_AGONY3D::ObjectHelpers
{
	inline Real inverseOrZero(Real value)
	{
		return value > Real(0) ? Real(1) / value : Real(0);
	}

	// Shortest rotation that takes local +Y to the direction of 'axis'. Identity for a zero axis.
	inline Quat rotationFromUpAxis(const Vec3& axis)
	{
		const Real length = glm::length(axis);
		if (length <= Real(0))
		{
			return Quat(1, 0, 0, 0);
		}

		const Vec3 direction = axis / length;
		if (direction.y < Real(-0.9999))
		{
			return Quat(0, 1, 0, 0);
		}
		return glm::normalize(Quat(Real(1) + direction.y, direction.z, Real(0), -direction.x));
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
		return glm::length(colliders.comOffset[colliderIndex]) + colliders.maxExtent[colliderIndex];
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
