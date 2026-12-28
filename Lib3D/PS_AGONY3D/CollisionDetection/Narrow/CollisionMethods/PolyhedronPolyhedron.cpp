#include "../HullCollision.h"

#include "Common/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

namespace PS_AGONY3D
{
	void NarrowPhaseCollisionDetector::collisionPolyhedronPolyhedron(
		std::span<const DensePair> pairs,
		AppendBuffer<CollisionData>& outCollisionData)
	{
		TRACY_SCOPE_N("Polyhedron-polyhedron collision");

		const Real* ECSTASY_RESTRICT positionXPtr = colliders.worldPosX;
		const Real* ECSTASY_RESTRICT positionYPtr = colliders.worldPosY;
		const Real* ECSTASY_RESTRICT positionZPtr = colliders.worldPosZ;
		const Quat* ECSTASY_RESTRICT rotationPtr = colliders.worldRotation;
		const DenseIndex* ECSTASY_RESTRICT shapeIndexPtr = colliders.shapeIndex;

		const PolyhedronGeometry* ECSTASY_RESTRICT geometryPtr = polyhedra.geometry;

		TransformedHull hullB_inA;

		for (auto [indexA, indexB] : pairs)
		{
			const Vec3 positionA = { positionXPtr[indexA], positionYPtr[indexA], positionZPtr[indexA] };
			const Vec3 positionB = { positionXPtr[indexB], positionYPtr[indexB], positionZPtr[indexB] };

			const Mat3 rotationA = glm::mat3_cast(rotationPtr[indexA]);
			const Mat3 inverseA = glm::transpose(rotationA);

			hullB_inA.set(
				geometryPtr[shapeIndexPtr[indexB]].view(),
				inverseA * glm::mat3_cast(rotationPtr[indexB]),
				inverseA * (positionB - positionA)
			);

			collideHulls(
				indexA, indexB,
				geometryPtr[shapeIndexPtr[indexA]].view(), hullB_inA.hull,
				positionA, rotationA,
				outCollisionData
			);
		}
	}
}
