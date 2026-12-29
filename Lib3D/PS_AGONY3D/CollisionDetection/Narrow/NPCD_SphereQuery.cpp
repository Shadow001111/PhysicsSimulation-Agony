#include "NarrowPhaseCollisionDetector.h"
#include "Constants.h"

#include "PS_AGONY3D/Geometry/HullQueries.h"
#include "PS_AGONY3D/Geometry/SegmentQueries.h"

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
			case ColliderShapeType::Box: signedDistance = sdfBox(colliderIndex, shapeIndex, position, radius); break;
			case ColliderShapeType::Polyhedron: signedDistance = sdfPolyhedron(colliderIndex, shapeIndex, position, radius); break;
			case ColliderShapeType::Capsule: signedDistance = sdfCapsule(colliderIndex, shapeIndex, position, radius); break;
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

	__forceinline Real NarrowPhaseCollisionDetector::sdfCapsule(DenseIndex collider, DenseIndex shape, Vec3 position, Real radius) const
	{
		const Vec3 colliderPos = { colliders.worldPosX[collider], colliders.worldPosY[collider], colliders.worldPosZ[collider] };
		const Vec3 axis = capsuleAxis(colliders.worldRotation[collider]);
		const Real capsuleRadius = capsules.radius[shape];
		const Real halfLength = capsules.halfLength[shape];

		const Real along = std::clamp(glm::dot(position - colliderPos, axis), -halfLength, halfLength);
		const Vec3 delta = colliderPos + axis * along - position;
		const Real distSquared = glm::dot(delta, delta);

		const Real radiusSum = capsuleRadius + radius;
		if (radiusSum <= Real(0) || distSquared >= radiusSum * radiusSum)
		{
			return NO_HIT;
		}

		return std::sqrt(distSquared) - capsuleRadius;
	}

	__forceinline Real NarrowPhaseCollisionDetector::sdfBox(DenseIndex collider, DenseIndex shape, Vec3 position, Real radius) const
	{
		const Vec3 colliderPos = { colliders.worldPosX[collider], colliders.worldPosY[collider], colliders.worldPosZ[collider] };
		const Vec3 halfExtents = { boxes.halfWidth[shape], boxes.halfHeight[shape], boxes.halfDepth[shape] };

		const Vec3 localPosition = glm::conjugate(colliders.worldRotation[collider]) * (position - colliderPos);
		const Vec3 distance = glm::abs(localPosition) - halfExtents;

		// Outside along one axis by at least 'radius': the distance cannot be smaller. Skips the sqrt.
		const Real maxD = std::fmax(distance.x, std::fmax(distance.y, distance.z));
		if (maxD > Real(0) && maxD >= radius) return NO_HIT;

		const Real distOutside = glm::length(glm::max(distance, Vec3(0)));
		const Real distInside = std::fmin(Real(0), maxD);

		return distInside + distOutside;
	}

	__forceinline Real NarrowPhaseCollisionDetector::sdfPolyhedron(DenseIndex collider, DenseIndex shape, Vec3 position, Real radius) const
	{
		const Vec3 colliderPos = { colliders.worldPosX[collider], colliders.worldPosY[collider], colliders.worldPosZ[collider] };
		const HullView& hull = polyhedra.geometry[shape].view();

		const Vec3 localPosition = glm::conjugate(colliders.worldRotation[collider]) * (position - colliderPos);

		uint32_t faceIndex;
		const Real separation = findMaxSeparation(hull, localPosition, faceIndex);
		if (separation <= Real(0)) return separation;
		if (separation >= radius) return NO_HIT;

		return std::sqrt(findClosestPoint(hull, localPosition).squaredDistance);
	}
}
