#include "../NarrowPhaseCollisionDetector.h"
#include "../Constants.h"

#include "PS_AGONY3D/Geometry/HullQueries.h"

#include "Common/Profiling/TracyProfiler.h"
#include "Ecstasy/Core/Portability.h"

namespace PS_AGONY3D
{
	void NarrowPhaseCollisionDetector::collisionSpherePolyhedron(
		std::span<const DensePair> pairs,
		AppendBuffer<CollisionData>& outCollisionData)
	{
		TRACY_SCOPE_N("Sphere-polyhedron collision");

		const Real* ECSTASY_RESTRICT positionXPtr = colliders.worldPosX;
		const Real* ECSTASY_RESTRICT positionYPtr = colliders.worldPosY;
		const Real* ECSTASY_RESTRICT positionZPtr = colliders.worldPosZ;
		const Quat* ECSTASY_RESTRICT rotationPtr = colliders.worldRotation;
		const DenseIndex* ECSTASY_RESTRICT shapeIndexPtr = colliders.shapeIndex;

		const Real* ECSTASY_RESTRICT radiusPtr = spheres.radius;
		const PolyhedronGeometry* ECSTASY_RESTRICT geometryPtr = polyhedra.geometry;

		for (auto [indexA, indexB] : pairs)
		{
			const Vec3 positionA = { positionXPtr[indexA], positionYPtr[indexA], positionZPtr[indexA] };
			const Vec3 positionB = { positionXPtr[indexB], positionYPtr[indexB], positionZPtr[indexB] };

			const Real radiusA = radiusPtr[shapeIndexPtr[indexA]];
			const HullView& hullB = geometryPtr[shapeIndexPtr[indexB]].view();
			const Quat rotationB = rotationPtr[indexB];

			const Vec3 sphereLocalPosition = glm::conjugate(rotationB) * (positionA - positionB);

			uint32_t faceIndex;
			const Real separation = findMaxSeparation(hullB, sphereLocalPosition, faceIndex);
			if (separation >= radiusA) continue;

			Vec3 normalLocal = -hullB.planes[faceIndex].normal; // From the sphere into the hull.
			Real depth = radiusA - separation;
			uint32_t contactId = faceIndex;

			// Center outside: the closest point may lie on an edge or a vertex.
			if (separation > ZERO_DIVISION_BOUNDARY)
			{
				const HullClosestPoint closest = findClosestPoint(hullB, sphereLocalPosition);
				if (closest.squaredDistance >= radiusA * radiusA) continue;

				const Real distance = std::sqrt(closest.squaredDistance);
				normalLocal = (closest.point - sphereLocalPosition) * (Real(1) / distance);
				depth = radiusA - distance;
				contactId = closest.featureId;
			}

			const Vec3 normal = rotationB * normalLocal;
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
