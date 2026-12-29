#include "../HullCollision.h"

#include "Common/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

namespace PS_AGONY3D
{
	namespace
	{
		// Box faces against the bounds of the hull, both in the box frame.
		Real queryBoxFaces(const HullView& box, const HullView& hull, uint32_t& faceOut) noexcept
		{
			Vec3 lower{ std::numeric_limits<Real>::max() };
			Vec3 upper{ -std::numeric_limits<Real>::max() };
			for (const Vec3& vertex : hull.vertices)
			{
				for (int axis = 0; axis < 3; axis++)
				{
					lower[axis] = std::fmin(lower[axis], vertex[axis]);
					upper[axis] = std::fmax(upper[axis], vertex[axis]);
				}
			}

			Real maxSeparation = -std::numeric_limits<Real>::max();
			faceOut = 0;
			for (uint32_t i = 0; i < uint32_t(box.planes.size()); i++)
			{
				const HullPlane& plane = box.planes[i];
				Real separation = -plane.offset;
				for (int axis = 0; axis < 3; axis++)
				{
					separation += std::fmin(plane.normal[axis] * lower[axis], plane.normal[axis] * upper[axis]);
				}
				if (separation > maxSeparation)
				{
					maxSeparation = separation;
					faceOut = i;
					if (separation > Real(0)) break;
				}
			}
			return maxSeparation;
		}

		// Hull faces against a box centered at the origin.
		Real queryFacesAgainstBox(const HullView& hull, const Vec3& halfExtents, uint32_t& faceOut) noexcept
		{
			Real maxSeparation = -std::numeric_limits<Real>::max();
			faceOut = 0;
			for (uint32_t i = 0; i < uint32_t(hull.planes.size()); i++)
			{
				const HullPlane& plane = hull.planes[i];
				const Real separation = -glm::dot(glm::abs(plane.normal), halfExtents) - plane.offset;
				if (separation > maxSeparation)
				{
					maxSeparation = separation;
					faceOut = i;
					if (separation > Real(0)) break;
				}
			}
			return maxSeparation;
		}
	}

	void NarrowPhaseCollisionDetector::collisionBoxPolyhedron(
		std::span<const DensePair> pairs,
		AppendBuffer<CollisionData>& outCollisionData)
	{
		TRACY_SCOPE_N("Box-polyhedron collision");

		const Real* ECSTASY_RESTRICT positionXPtr = colliders.worldPosX;
		const Real* ECSTASY_RESTRICT positionYPtr = colliders.worldPosY;
		const Real* ECSTASY_RESTRICT positionZPtr = colliders.worldPosZ;
		const Quat* ECSTASY_RESTRICT rotationPtr = colliders.worldRotation;
		const DenseIndex* ECSTASY_RESTRICT shapeIndexPtr = colliders.shapeIndex;

		const Real* ECSTASY_RESTRICT halfWidthPtr = boxes.halfWidth;
		const Real* ECSTASY_RESTRICT halfHeightPtr = boxes.halfHeight;
		const Real* ECSTASY_RESTRICT halfDepthPtr = boxes.halfDepth;
		const PolyhedronGeometry* ECSTASY_RESTRICT geometryPtr = polyhedra.geometry;

		TransformedHull hullB_inA;

		for (auto [indexA, indexB] : pairs)
		{
			const Vec3 positionA = { positionXPtr[indexA], positionYPtr[indexA], positionZPtr[indexA] };
			const Vec3 positionB = { positionXPtr[indexB], positionYPtr[indexB], positionZPtr[indexB] };

			const DenseIndex shapeA = shapeIndexPtr[indexA];
			const Vec3 halfExtentsA = { halfWidthPtr[shapeA], halfHeightPtr[shapeA], halfDepthPtr[shapeA] };
			const BoxHull boxA{ halfExtentsA };

			const Mat3 rotationA = glm::mat3_cast(rotationPtr[indexA]);
			const Mat3 inverseA = glm::transpose(rotationA);

			hullB_inA.set(
				geometryPtr[shapeIndexPtr[indexB]].view(),
				inverseA * glm::mat3_cast(rotationPtr[indexB]),
				inverseA * (positionB - positionA)
			);

			const auto& boxView = boxA.view();

			uint32_t faceA;
			const Real separationA = queryBoxFaces(boxView, hullB_inA.hull, faceA);
			if (separationA > Real(0)) continue;

			uint32_t faceB;
			const Real separationB = queryFacesAgainstBox(hullB_inA.hull, halfExtentsA, faceB);
			if (separationB > Real(0)) continue;

			collideQueriedHulls(
				indexA, indexB,
				boxView, hullB_inA.hull,
				positionA, rotationA,
				faceA, separationA, faceB, separationB,
				outCollisionData
			);
		}
	}
}
