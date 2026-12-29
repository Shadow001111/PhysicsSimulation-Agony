#include "../CapsuleCollision.h"

#include "PS_AGONY3D/Geometry/HullQueries.h"

#include "Common/Profiling/TracyProfiler.h"
#include "Ecstasy/Core/Portability.h"

#include <limits>

namespace PS_AGONY3D
{
	void NarrowPhaseCollisionDetector::collisionPolyhedronCapsule(
		std::span<const DensePair> pairs,
		AppendBuffer<CollisionData>& outCollisionData)
	{
		TRACY_SCOPE_N("Polyhedron-capsule collision");

		const Real* ECSTASY_RESTRICT positionXPtr = colliders.worldPosX;
		const Real* ECSTASY_RESTRICT positionYPtr = colliders.worldPosY;
		const Real* ECSTASY_RESTRICT positionZPtr = colliders.worldPosZ;
		const Quat* ECSTASY_RESTRICT rotationPtr = colliders.worldRotation;
		const DenseIndex* ECSTASY_RESTRICT shapeIndexPtr = colliders.shapeIndex;

		const PolyhedronGeometry* ECSTASY_RESTRICT geometryPtr = polyhedra.geometry;
		const Real* ECSTASY_RESTRICT halfLengthPtr = capsules.halfLength;
		const Real* ECSTASY_RESTRICT radiusPtr = capsules.radius;

		for (auto [indexA, indexB] : pairs)
		{
			const Vec3 positionA = { positionXPtr[indexA], positionYPtr[indexA], positionZPtr[indexA] };
			const Vec3 positionB = { positionXPtr[indexB], positionYPtr[indexB], positionZPtr[indexB] };

			const HullView& hull = geometryPtr[shapeIndexPtr[indexA]].view();
			const DenseIndex shapeB = shapeIndexPtr[indexB];
			const Real halfLength = halfLengthPtr[shapeB];
			const Real radius = radiusPtr[shapeB];

			// Capsule core in the hull frame.
			const Mat3 rotation = glm::mat3_cast(rotationPtr[indexA]);
			const Mat3 inverseRotation = glm::transpose(rotation);
			const Vec3 center = inverseRotation * (positionB - positionA);
			const Vec3 direction = inverseRotation * capsuleAxis(rotationPtr[indexB]);
			const Vec3 start = center - direction * halfLength;
			const Vec3 delta = direction * (halfLength * Real(2));
			const Vec3 end = start + delta;

			Real faceSeparation = -std::numeric_limits<Real>::max();
			uint32_t faceIndex = 0;
			for (uint32_t i = 0; i < uint32_t(hull.planes.size()); i++)
			{
				const HullPlane& plane = hull.planes[i];
				const Real separation = std::fmin(glm::dot(plane.normal, start), glm::dot(plane.normal, end)) - plane.offset;
				if (separation > faceSeparation)
				{
					faceSeparation = separation;
					faceIndex = i;
					if (separation >= radius) break;
				}
			}
			if (faceSeparation >= radius) continue;

			// Separating axes of the hull edges and the core, needed only when the faces overlap.
			Real edgeSeparation = -std::numeric_limits<Real>::max();
			Vec3 edgeNormal{ 0 };
			uint32_t edgeIndex = 0;
			if (faceSeparation <= Real(0))
			{
				bool found = false;
				Real bestSignedSquare = 0; // Separation times its absolute value.
				Real bestSquaredLength = 1;
				Real bestProjection = 0;

				for (uint32_t i = 0; i < uint32_t(hull.edges.size()); i++)
				{
					const HullEdge edge = hull.edges[i];
					const Vec3 normalA = hull.planes[edge.faceA].normal;
					const Vec3 normalB = hull.planes[edge.faceB].normal;
					// The edge supports the hull along a side of the core only if its normals are on both sides of it.
					if (glm::dot(normalA, direction) * glm::dot(normalB, direction) >= Real(0)) continue;

					const Vec3 vertex = hull.vertices[edge.vertexA];
					Vec3 normal = glm::cross(hull.vertices[edge.vertexB] - vertex, direction);
					const Real squaredLength = glm::dot(normal, normal);
					if (squaredLength < ZERO_DIVISION_BOUNDARY_SQUARED) continue;

					Real projection = glm::dot(normal, center - vertex);
					if (glm::dot(normal, normalA + normalB) < Real(0))
					{
						normal = -normal;
						projection = -projection;
					}

					const Real signedSquare = projection * std::fabs(projection);
					if (found && signedSquare <= bestSignedSquare * squaredLength) continue;

					found = true;
					bestSignedSquare = signedSquare / squaredLength;
					bestSquaredLength = squaredLength;
					bestProjection = projection;
					edgeNormal = normal;
					edgeIndex = i;
				}
				if (found)
				{
					const Real inverseLength = Real(1) / std::sqrt(bestSquaredLength);
					edgeSeparation = bestProjection * inverseLength;
					edgeNormal *= inverseLength;
				}
				if (edgeSeparation >= radius) continue;
			}

			const bool disjoint = faceSeparation > Real(0) || edgeSeparation > Real(0);
			const bool tryFace = disjoint ? faceSeparation > Real(0) : edgeSeparation <= faceSeparation + SAT_EPSILON;

			if (tryFace)
			{
				const HullPlane& plane = hull.planes[faceIndex];
				const HullFace face = hull.faces[faceIndex];
				const uint8_t* indices = hull.faceIndices + face.firstIndex;

				Real enter = Real(0);
				Real exit = Real(1);
				Vec3 sideStart = hull.vertices[indices[face.count - 1]];
				for (uint32_t i = 0; i < face.count && enter <= exit; i++)
				{
					const Vec3 sideEnd = hull.vertices[indices[i]];
					const Vec3 inward = glm::cross(plane.normal, sideEnd - sideStart);
					const Real startDistance = glm::dot(inward, start - sideStart);
					const Real endDistance = glm::dot(inward, end - sideStart);
					sideStart = sideEnd;

					if (startDistance < Real(0) && endDistance < Real(0)) exit = -Real(1);
					else if (startDistance < Real(0)) enter = std::fmax(enter, startDistance / (startDistance - endDistance));
					else if (endDistance < Real(0)) exit = std::fmin(exit, startDistance / (startDistance - endDistance));
				}

				// A disjoint core sees the face only if its closest point is over it.
				const Real lowest = std::fmin(
					glm::dot(plane.normal, start + delta * enter),
					glm::dot(plane.normal, start + delta * exit)
				) - plane.offset;

				if ((!disjoint || lowest <= faceSeparation + SAT_EPSILON) && addFaceContacts(
					outCollisionData, indexA, indexB,
					plane.normal, plane.offset, faceIndex,
					start, delta, enter, exit, radius,
					positionA, rotation))
				{
					continue;
				}
			}

			if (disjoint)
			{
				// Past the faces, the closest points lie on a hull edge.
				Real squaredDistance = radius * radius;
				Vec3 closestCore{};
				Vec3 closestHull{};
				uint32_t featureId = 0;
				for (const HullEdge edge : hull.edges)
				{
					const Vec3 edgeStart = hull.vertices[edge.vertexA];
					const Vec3 edgeDelta = hull.vertices[edge.vertexB] - edgeStart;
					const SegmentParameters parameters = closestSegmentParameters(start, delta, edgeStart, edgeDelta);

					const Vec3 corePoint = start + delta * parameters.first;
					const Vec3 hullPoint = edgeStart + edgeDelta * parameters.second;
					const Vec3 offset = corePoint - hullPoint;
					const Real candidate = glm::dot(offset, offset);
					if (candidate >= squaredDistance) continue;

					squaredDistance = candidate;
					closestCore = corePoint;
					closestHull = hullPoint;

					if (parameters.second <= Real(0)) featureId = HULL_VERTEX_FEATURE | edge.vertexA;
					else if (parameters.second >= Real(1)) featureId = HULL_VERTEX_FEATURE | edge.vertexB;
					else featureId = HULL_EDGE_FEATURE | (uint32_t(edge.vertexA) << 8) | edge.vertexB;
				}
				if (squaredDistance >= radius * radius) continue;

				const Real distance = std::sqrt(squaredDistance);
				if (distance < ZERO_DIVISION_BOUNDARY) continue;

				const Vec3 normal = (closestCore - closestHull) * (Real(1) / distance);
				addSingleContact(
					outCollisionData, indexA, indexB,
					rotation * normal, radius - distance,
					positionA + rotation * (closestCore - normal * radius),
					featureId
				);
				continue;
			}

			if (edgeSeparation == -std::numeric_limits<Real>::max()) continue;

			const HullEdge edge = hull.edges[edgeIndex];
			const Vec3 edgeStart = hull.vertices[edge.vertexA];
			const SegmentParameters parameters = closestSegmentParameters(
				start, delta, edgeStart, hull.vertices[edge.vertexB] - edgeStart
			);

			addSingleContact(
				outCollisionData, indexA, indexB,
				rotation * edgeNormal, radius - edgeSeparation,
				positionA + rotation * (start + delta * parameters.first - edgeNormal * radius),
				HULL_EDGE_FEATURE | (uint32_t(edge.vertexA) << 8) | edge.vertexB
			);
		}
	}
}
