#include "NarrowPhaseCollisionDetector.h"
#include "Constants.h"

#include "Ecstasy/Core/Portability.h"

#include <cmath>
#include <limits>

namespace PS_AGONY3D
{
	namespace
	{
		constexpr Real NO_HIT = std::numeric_limits<Real>::max();
	}

	void NarrowPhaseCollisionDetector::findCollisionsInSphere(
		std::span<const DenseIndex> collidersToCheck,
		Vec3 position, Real radius,
		std::vector<std::pair<DenseIndex, Real>>& outColliding
	) const
	{
		for (DenseIndex colliderIndex : collidersToCheck)
		{
			const DenseIndex shapeIndex = colliders.shapeIndex[colliderIndex];

			Real signedDistance;
			switch (ColliderShapeType(colliders.shapeType[colliderIndex]))
			{
			case ColliderShapeType::Sphere: signedDistance = sdfSphere(colliderIndex, shapeIndex, position, radius); break;
			default: continue;
			}

			if (signedDistance < radius)
			{
				outColliding.emplace_back(colliderIndex, signedDistance);
			}
		}
	}

	__forceinline Real NarrowPhaseCollisionDetector::sdfSphere(DenseIndex collider, DenseIndex shape, Vec3 position, Real radius) const
	{
		const Vec3 colliderPos = { colliders.worldPosX[collider], colliders.worldPosY[collider], colliders.worldPosZ[collider] };
		const Real otherRadius = spheres.radius[shape];
		const Vec3 delta = colliderPos - position;
		const Real distSquared = glm::dot(delta, delta);

		// Colliding iff dist < otherRadius + radius: decide on squared values, sqrt only on a hit.
		const Real radiusSum = otherRadius + radius;
		if (radiusSum <= Real(0) || distSquared >= radiusSum * radiusSum)
		{
			return NO_HIT;
		}

		return std::sqrt(distSquared) - otherRadius;
	}
}
