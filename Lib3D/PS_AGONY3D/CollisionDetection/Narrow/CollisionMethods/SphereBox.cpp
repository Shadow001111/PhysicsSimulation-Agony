#include "../NarrowPhaseCollisionDetector.h"
#include "../Constants.h"

#include "Common/Profiling/TracyProfiler.h"
#include "Ecstasy/Core/Portability.h"

namespace PS_AGONY3D
{
	void NarrowPhaseCollisionDetector::collisionSphereBox(
		std::span<const DensePair> pairs,
		AppendBuffer<CollisionData>& outCollisionData)
	{
		TRACY_SCOPE_N("Sphere-box collision");

		const Real* ECSTASY_RESTRICT positionXPtr = colliders.worldPosX;
		const Real* ECSTASY_RESTRICT positionYPtr = colliders.worldPosY;
		const Real* ECSTASY_RESTRICT positionZPtr = colliders.worldPosZ;
		const Quat* ECSTASY_RESTRICT rotationPtr = colliders.worldRotation;
		const DenseIndex* ECSTASY_RESTRICT shapeIndexPtr = colliders.shapeIndex;

		const Real* ECSTASY_RESTRICT radiusPtr = spheres.radius;
		const Real* ECSTASY_RESTRICT halfWidthPtr = boxes.halfWidth;
		const Real* ECSTASY_RESTRICT halfHeightPtr = boxes.halfHeight;
		const Real* ECSTASY_RESTRICT halfDepthPtr = boxes.halfDepth;

		for (auto [indexA, indexB] : pairs)
		{
			const Vec3 positionA = { positionXPtr[indexA], positionYPtr[indexA], positionZPtr[indexA] };
			const Vec3 positionB = { positionXPtr[indexB], positionYPtr[indexB], positionZPtr[indexB] };

			const DenseIndex shapeA = shapeIndexPtr[indexA];
			const DenseIndex shapeB = shapeIndexPtr[indexB];

			const Real radiusA = radiusPtr[shapeA];
			const Vec3 halfExtentsB = { halfWidthPtr[shapeB], halfHeightPtr[shapeB], halfDepthPtr[shapeB] };

			const Quat rotationB = rotationPtr[indexB];

			const Vec3 sphereLocalPosition = glm::conjugate(rotationB) * (positionA - positionB);
			const Vec3 closestLocal = glm::clamp(sphereLocalPosition, -halfExtentsB, halfExtentsB);

			const Vec3 deltaLocal = closestLocal - sphereLocalPosition;
			const Real squaredDistance = glm::dot(deltaLocal, deltaLocal);

			if (squaredDistance >= radiusA * radiusA) continue;

			if (squaredDistance >= ZERO_DIVISION_BOUNDARY_SQUARED) [[likely]]
			{
				const Real distance = std::sqrt(squaredDistance);
				const Real invDistance = Real(1) / distance;

				const Vec3 normal = (rotationB * deltaLocal) * invDistance;
				const Real depth = radiusA - distance;
				const Vec3 contactOnSphere = positionA + normal * radiusA;

				uint32_t contactId = 0;
				contactId |= (uint32_t)(sphereLocalPosition.x > halfExtentsB.x);       // Bit 0 (1): BOX_FACE_RIGHT
				contactId |= (uint32_t)(sphereLocalPosition.x < -halfExtentsB.x) << 1; // Bit 1 (2): BOX_FACE_LEFT
				contactId |= (uint32_t)(sphereLocalPosition.y > halfExtentsB.y) << 2;  // Bit 2 (4): BOX_FACE_TOP
				contactId |= (uint32_t)(sphereLocalPosition.y < -halfExtentsB.y) << 3; // Bit 3 (8): BOX_FACE_BOTTOM
				contactId |= (uint32_t)(sphereLocalPosition.z > halfExtentsB.z) << 4;  // Bit 4 (16): BOX_FACE_FRONT
				contactId |= (uint32_t)(sphereLocalPosition.z < -halfExtentsB.z) << 5; // Bit 5 (32): BOX_FACE_BACK

				outCollisionData.emplace_back(
					indexA, indexB,
					normal,
					depth,
					1,
					contactOnSphere, Vec3(), Vec3(), Vec3(),
					contactId, 0, 0, 0
				);
				continue;
			}

			// Sphere center inside box: choose nearest face.
			const Vec3 faceDistance = halfExtentsB - glm::abs(sphereLocalPosition);
			uint32_t elementIndex = 0;
			if (faceDistance.y <= faceDistance[elementIndex]) elementIndex = 1;
			if (faceDistance.z <= faceDistance[elementIndex]) elementIndex = 2;
			const Real minPen = faceDistance[elementIndex];

			const Real sign = std::copysign(Real(1), sphereLocalPosition[elementIndex]);

			Vec3 normalLocal{ 0 };
			normalLocal[elementIndex] = sign;

			const uint32_t contactId = 1 << (uint32_t(sign <= 0) + (elementIndex << 1));

			const Vec3 normal = -(rotationB * normalLocal);
			const Real depth = radiusA + minPen;
			const Vec3 contactOnSphere = positionA + normal * radiusA;

			outCollisionData.emplace_back(
				indexA, indexB,
				normal,
				depth,
				1,
				contactOnSphere, Vec3(), Vec3(), Vec3(),
				contactId, 0, 0, 0
			);
		}
	}
}
