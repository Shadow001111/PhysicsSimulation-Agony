#include "../NarrowPhaseCollisionDetector.h"
#include "../Constants.h"

#include "Common/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

namespace PS_AGONY3D
{
	void NarrowPhaseCollisionDetector::collisionSphereSphere(
		std::span<const DensePair> pairs,
		AppendBuffer<CollisionData>& outCollisionData)
	{
		TRACY_SCOPE_N("Sphere-sphere collision");

		const Real* ECSTASY_RESTRICT positionXPtr = colliders.worldPosX;
		const Real* ECSTASY_RESTRICT positionYPtr = colliders.worldPosY;
		const Real* ECSTASY_RESTRICT positionZPtr = colliders.worldPosZ;
		const DenseIndex* ECSTASY_RESTRICT shapeIndexPtr = colliders.shapeIndex;

		const Real* ECSTASY_RESTRICT radiusPtr = spheres.radius;

		const size_t pairCount = pairs.size();
		for (size_t i = 0; i < pairCount; i++)
		{
			auto [indexA, indexB] = pairs[i];

			const Vec3 positionA = { positionXPtr[indexA], positionYPtr[indexA], positionZPtr[indexA] };
			const Vec3 positionB = { positionXPtr[indexB], positionYPtr[indexB], positionZPtr[indexB] };

			const DenseIndex shapeA = shapeIndexPtr[indexA];
			const DenseIndex shapeB = shapeIndexPtr[indexB];

			const Real radiusA = radiusPtr[shapeA];
			const Real radiusB = radiusPtr[shapeB];

			const Vec3 deltaPosition = positionB - positionA;
			const Real radiusSum = radiusA + radiusB;
			const Real squaredDistance = glm::dot(deltaPosition, deltaPosition);

			if (squaredDistance >= radiusSum * radiusSum)
			{
				continue;
			}

			const Real distance = std::sqrt(squaredDistance);
			const Real depth = radiusSum - distance;

			Vec3 normal;
			if (distance < ZERO_DIVISION_BOUNDARY) [[unlikely]]
			{
				normal = DEFAULT_NORMAL;
			}
			else
			{
				const Real invDistance = Real(1.0) / distance;
				normal = deltaPosition * invDistance;
			}

			outCollisionData.emplace_back(
				indexA, indexB,
				normal,
				depth,
				1,
				positionA + normal * radiusA,
				Vec3(),
				Vec3(),
				Vec3(),
				0,
				0,
				0,
				0
			);
		}
	}
}