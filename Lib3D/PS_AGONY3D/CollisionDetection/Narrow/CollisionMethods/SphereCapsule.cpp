#include "../CapsuleCollision.h"

#include "Common/Profiling/TracyProfiler.h"
#include "Ecstasy/Core/Portability.h"

#include <limits>

namespace PS_AGONY3D
{
	void NarrowPhaseCollisionDetector::collisionSphereCapsule(
		std::span<const DensePair> pairs,
		AppendBuffer<CollisionData>& outCollisionData)
	{
		TRACY_SCOPE_N("Sphere-capsule collision");

		const Real* ECSTASY_RESTRICT positionXPtr = colliders.worldPosX;
		const Real* ECSTASY_RESTRICT positionYPtr = colliders.worldPosY;
		const Real* ECSTASY_RESTRICT positionZPtr = colliders.worldPosZ;
		const Quat* ECSTASY_RESTRICT rotationPtr = colliders.worldRotation;
		const DenseIndex* ECSTASY_RESTRICT shapeIndexPtr = colliders.shapeIndex;

		const Real* ECSTASY_RESTRICT sphereRadiusPtr = spheres.radius;
		const Real* ECSTASY_RESTRICT halfLengthPtr = capsules.halfLength;
		const Real* ECSTASY_RESTRICT capsuleRadiusPtr = capsules.radius;

		for (auto [indexA, indexB] : pairs)
		{
			const Vec3 positionA = { positionXPtr[indexA], positionYPtr[indexA], positionZPtr[indexA] };
			const Vec3 positionB = { positionXPtr[indexB], positionYPtr[indexB], positionZPtr[indexB] };

			const DenseIndex shapeB = shapeIndexPtr[indexB];
			const Real radiusA = sphereRadiusPtr[shapeIndexPtr[indexA]];
			const Real radiusSum = radiusA + capsuleRadiusPtr[shapeB];
			const Real halfLength = halfLengthPtr[shapeB];

			const Vec3 axis = capsuleAxis(rotationPtr[indexB]);
			const Real along = std::clamp(glm::dot(positionA - positionB, axis), -halfLength, halfLength);
			const Vec3 delta = positionB + axis * along - positionA;
			const Real squaredDistance = glm::dot(delta, delta);
			if (squaredDistance >= radiusSum * radiusSum)
			{
				continue;
			}

			const Real distance = std::sqrt(squaredDistance);

			Vec3 normal;
			if (distance < ZERO_DIVISION_BOUNDARY) [[unlikely]]
			{
				normal = anyPerpendicular(axis);
			}
			else
			{
				normal = delta * (Real(1) / distance);
			}

			addSingleContact(outCollisionData, indexA, indexB, normal, radiusSum - distance, positionA + normal * radiusA, 0);
		}
	}
}
