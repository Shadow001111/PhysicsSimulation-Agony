#pragma once
#include "NarrowPhaseCollisionDetector.h"
#include "Constants.h"
#include "HelperMethods.h"

#include "PS_AGONY3D/Geometry/HullQueries.h"

#include <cmath>
#include <limits>
#include <vector>

namespace PS_AGONY3D
{
	constexpr uint32_t HULL_EDGE_CONTACT_TAG = 0x40000000u;

	// Face of 'reference' with the largest separation from 'other'. Stops at the first separating one.
	// Faces that can't reach 'threshold' are skipped: if all are, the lowest Real is returned.
	inline Real queryFaces(
		const HullView& reference, const HullView& other, uint32_t& faceOut,
		Real threshold = -std::numeric_limits<Real>::max()
	)
	{
		// Inscribed spheres bound the separation of a face by dot(normal, centerOffset) - radiusSum.
		const Vec3 centerOffset = other.center - reference.center;
		const Real radiusSum = reference.innerRadius + other.innerRadius - INNER_RADIUS_MARGIN;
		const uint32_t faceCount = uint32_t(reference.planes.size());

		uint32_t seedFace = 0;
		Real seedAlignment = -std::numeric_limits<Real>::max();
		for (uint32_t i = 0; i < faceCount; i++)
		{
			const Real alignment = glm::dot(reference.planes[i].normal, centerOffset);
			if (alignment > seedAlignment)
			{
				seedAlignment = alignment;
				seedFace = i;
			}
		}

		Real maxSeparation = -std::numeric_limits<Real>::max();
		faceOut = seedFace;

		const auto testFace = [&](uint32_t faceIndex)
			{
				const HullPlane& plane = reference.planes[faceIndex];
				const Real upperBound = glm::dot(plane.normal, centerOffset) - radiusSum;
				if (upperBound < std::fmax(maxSeparation, threshold)) return;

				const Real separation = minProjection(other, plane.normal) - plane.offset;
				if (separation > maxSeparation)
				{
					maxSeparation = separation;
					faceOut = faceIndex;
				}
			};

		testFace(seedFace);
		for (uint32_t i = 0; i < faceCount && maxSeparation <= Real(0); i++)
		{
			if (i != seedFace)
			{
				testFace(i);
			}
		}
		return maxSeparation;
	}

	struct EdgeQuery
	{
		Real separation = -std::numeric_limits<Real>::max();
		uint32_t edgeA = 0;
		uint32_t edgeB = 0;
		Vec3 normal{ 0 }; // From A to B.
	};

	// Edge of hull B, prepared for testing against every edge of hull A.
	struct HullEdgeData
	{
		Vec3 negatedNormalA;
		Vec3 negatedNormalB;
		Vec3 arcNormal;
		Vec3 point;
		Vec3 direction;
		uint32_t index;
	};

	// True when some normal on the arc between 'normalA' and 'normalB' has dot(normal, centerOffset) >= bound.
	inline bool isEdgeCandidate(const Vec3& normalA, const Vec3& normalB, const Vec3& centerOffset, Real bound) noexcept
	{
		const Real projectionA = glm::dot(normalA, centerOffset);
		const Real projectionB = glm::dot(normalB, centerOffset);
		const Real cosine = glm::dot(normalA, normalB);
		const Real sineSquared = Real(1) - cosine * cosine;

		// Squared length of 'centerOffset' projected on the arc plane, times 'sineSquared'.
		const Real scaledSquaredLength = projectionA * projectionA + projectionB * projectionB
			- Real(2) * projectionA * projectionB * cosine;

		const bool isEndCandidate = std::fmax(projectionA, projectionB) >= bound;
		const bool isInteriorCandidate =
			(projectionA >= cosine * projectionB) & (projectionB >= cosine * projectionA)
			& ((bound <= Real(0)) | (sineSquared < CULL_PARALLEL_SIN_SQUARED)
				| (scaledSquaredLength >= bound * bound * sineSquared));

		return isEndCandidate | isInteriorCandidate;
	}

	// Edge pairs that can't reach 'threshold' are skipped.
	inline EdgeQuery queryEdges(
		const HullView& hullA, const HullView& hullB,
		Real threshold = -std::numeric_limits<Real>::max()
	)
	{
		const Vec3 centerOffset = hullB.center - hullA.center;
		const Real bound = threshold + hullA.innerRadius + hullB.innerRadius - INNER_RADIUS_MARGIN;

		static thread_local std::vector<HullEdgeData> edgesB;
		const uint32_t edgeCountB = uint32_t(hullB.edges.size());
		edgesB.resize(edgeCountB);
		uint32_t candidateCountB = 0;
		for (uint32_t j = 0; j < edgeCountB; j++)
		{
			const HullEdge edge = hullB.edges[j];
			if (!isEdgeCandidate(hullB.planes[edge.faceA].normal, hullB.planes[edge.faceB].normal, -centerOffset, bound)) continue;

			const Vec3 negatedNormalA = -hullB.planes[edge.faceA].normal;
			const Vec3 negatedNormalB = -hullB.planes[edge.faceB].normal;
			const Vec3 point = hullB.vertices[edge.vertexA];
			edgesB[candidateCountB++] = {
				negatedNormalA,
				negatedNormalB,
				glm::cross(negatedNormalB, negatedNormalA),
				point,
				hullB.vertices[edge.vertexB] - point,
				j
			};
		}

		EdgeQuery result;
		if (candidateCountB == 0) return result;

		bool found = false;
		Real bestSignedSquare = 0; // Separation times its absolute value.
		Real bestSquaredLength = 1;
		Real bestProjection = 0;
		Vec3 bestAxis{ 0 };

		for (uint32_t i = 0; i < uint32_t(hullA.edges.size()); i++)
		{
			const HullEdge edgeA = hullA.edges[i];
			const Vec3 normalA = hullA.planes[edgeA.faceA].normal;
			const Vec3 normalB = hullA.planes[edgeA.faceB].normal;
			if (!isEdgeCandidate(normalA, normalB, centerOffset, bound)) continue;

			const Vec3 arcNormal = glm::cross(normalB, normalA);
			const Vec3 pointA = hullA.vertices[edgeA.vertexA];
			const Vec3 directionA = hullA.vertices[edgeA.vertexB] - pointA;

			for (uint32_t j = 0; j < candidateCountB; j++)
			{
				const HullEdgeData& edgeB = edgesB[j];

				// The edges build a face of the Minkowski difference only if their Gauss map arcs cross.
				const Real sideC = glm::dot(edgeB.negatedNormalA, arcNormal);
				const Real sideD = glm::dot(edgeB.negatedNormalB, arcNormal);
				if (sideC * sideD >= Real(0)) continue;

				const Real sideA = glm::dot(normalA, edgeB.arcNormal);
				const Real sideB = glm::dot(normalB, edgeB.arcNormal);
				if (sideA * sideB >= Real(0) || sideC * sideB <= Real(0)) continue;

				Vec3 axis = glm::cross(directionA, edgeB.direction);
				const Real squaredLength = glm::dot(axis, axis);
				if (squaredLength < ZERO_DIVISION_BOUNDARY_SQUARED) continue;

				if (glm::dot(axis, pointA - hullA.center) < Real(0)) axis = -axis;

				const Real projection = glm::dot(axis, edgeB.point - pointA);
				const Real signedSquare = projection * std::fabs(projection);
				if (found && signedSquare <= bestSignedSquare * squaredLength) continue;

				found = true;
				bestSignedSquare = signedSquare / squaredLength;
				bestSquaredLength = squaredLength;
				bestProjection = projection;
				bestAxis = axis;
				result.edgeA = i;
				result.edgeB = edgeB.index;

				if (projection > Real(0)) break;
			}
			if (bestProjection > Real(0)) break;
		}

		if (found)
		{
			const Real inverseLength = Real(1) / std::sqrt(bestSquaredLength);
			result.separation = bestProjection * inverseLength;
			result.normal = bestAxis * inverseLength;
		}
		return result;
	}

	// Both hulls are in the frame of A.
	inline void collideQueriedHulls(
		DenseIndex indexA, DenseIndex indexB,
		const HullView& hullA, const HullView& hullB,
		const Vec3& positionA, const Mat3& rotationA,
		uint32_t faceA, Real separationA,
		uint32_t faceB, Real separationB,
		AppendBuffer<CollisionData>& outCollisionData
	)
	{
		constexpr uint32_t FACE_CAPACITY = MAX_POLYHEDRON_FACE_VERTEX_COUNT;

		const bool refIsA = separationB <= separationA + SAT_EPSILON;
		const Real faceSeparation = refIsA ? separationA : separationB;

		const EdgeQuery edges = queryEdges(hullA, hullB, std::fmin(faceSeparation + SAT_EPSILON, Real(0)));
		if (edges.separation > Real(0)) return;

		// One has to beat the faces by SAT_EPSILON, so resting hulls keep a face manifold.
		if (edges.separation > faceSeparation + SAT_EPSILON)
		{
			const HullEdge edgeA = hullA.edges[edges.edgeA];
			const HullEdge edgeB = hullB.edges[edges.edgeB];
			const Vec3 startA = hullA.vertices[edgeA.vertexA];
			const Vec3 startB = hullB.vertices[edgeB.vertexA];
			const Vec3 directionA = hullA.vertices[edgeA.vertexB] - startA;
			const Vec3 directionB = hullB.vertices[edgeB.vertexB] - startB;

			// Closest points of the two edge segments. The edges are not parallel here.
			const Vec3 offset = startA - startB;
			const Real lengthA = glm::dot(directionA, directionA);
			const Real lengthB = glm::dot(directionB, directionB);
			const Real mixed = glm::dot(directionA, directionB);
			const Real offsetOnA = glm::dot(directionA, offset);
			const Real offsetOnB = glm::dot(directionB, offset);
			const Real timeA = std::clamp((mixed * offsetOnB - offsetOnA * lengthB) / (lengthA * lengthB - mixed * mixed), Real(0), Real(1));
			const Real timeB = std::clamp((mixed * timeA + offsetOnB) / lengthB, Real(0), Real(1));

			outCollisionData.emplace_back(
				indexA, indexB,
				rotationA * edges.normal,
				-edges.separation,
				1,
				positionA + rotationA * (startB + directionB * timeB), Vec3(), Vec3(), Vec3(),
				HULL_EDGE_CONTACT_TAG | (edges.edgeA << 8) | edges.edgeB, 0, 0, 0
			);
			return;
		}

		const HullView& reference = refIsA ? hullA : hullB;
		const HullView& incident = refIsA ? hullB : hullA;
		const uint32_t refFaceIndex = refIsA ? faceA : faceB;
		const Vec3 refNormal = reference.planes[refFaceIndex].normal;

		// Incident face: the most anti-parallel one.
		uint32_t incFaceIndex = 0;
		Real minDot = std::numeric_limits<Real>::max();
		for (uint32_t i = 0; i < uint32_t(incident.planes.size()); i++)
		{
			const Real dot = glm::dot(incident.planes[i].normal, refNormal);
			if (dot < minDot)
			{
				minDot = dot;
				incFaceIndex = i;
			}
		}

		ClipVertex polygonA[FACE_CAPACITY * 2];
		ClipVertex polygonB[FACE_CAPACITY * 2];
		ClipVertex* input = polygonA;
		ClipVertex* output = polygonB;

		const HullFace incFace = incident.faces[incFaceIndex];
		uint32_t count = incFace.count;
		for (uint32_t i = 0; i < count; i++)
		{
			input[i] = { incident.vertices[incident.faceIndices[incFace.firstIndex + i]], i, i };
		}

		// Clip against the side planes of the reference face.
		const HullFace refFace = reference.faces[refFaceIndex];
		const uint8_t* refIndices = reference.faceIndices + refFace.firstIndex;
		Vec3 start = reference.vertices[refIndices[refFace.count - 1]];
		for (uint32_t i = 0; i < refFace.count && count > 0; i++)
		{
			const Vec3 end = reference.vertices[refIndices[i]];
			count = clipPolygon<FACE_CAPACITY>(input, count, output, start, glm::cross(refNormal, end - start), i);
			std::swap(input, output);
			start = end;
		}

		// Keep points below the reference face.
		Vec3 candidates[FACE_CAPACITY * 2];
		uint32_t candidateIds[FACE_CAPACITY * 2];
		uint32_t candidateCount = 0;
		const Real refPlaneDist = reference.planes[refFaceIndex].offset;
		const uint32_t contactIdBase = (refIsA ? 0u : REFERENCE_BODY_TAG) | (refFaceIndex << 18) | (incFaceIndex << 10);
		for (uint32_t i = 0; i < count; i++)
		{
			if (glm::dot(input[i].point, refNormal) <= refPlaneDist + SAT_EPSILON)
			{
				candidates[candidateCount] = input[i].point;
				candidateIds[candidateCount] = contactIdBase | input[i].id;
				candidateCount++;
			}
		}
		if (candidateCount == 0) return;

		uint32_t selected[MAX_CONTACTS_PER_MANIFOLD];
		const uint32_t contactCount = reduceContacts(candidates, candidateCount, refNormal, selected);

		Vec3 contactPoints[MAX_CONTACTS_PER_MANIFOLD]{};
		uint32_t contactIds[MAX_CONTACTS_PER_MANIFOLD]{};
		for (uint32_t i = 0; i < contactCount; i++)
		{
			contactPoints[i] = positionA + rotationA * candidates[selected[i]];
			contactIds[i] = candidateIds[selected[i]];
		}

		outCollisionData.emplace_back(
			indexA, indexB,
			rotationA * (refIsA ? refNormal : -refNormal),
			-faceSeparation,
			contactCount,
			contactPoints[0], contactPoints[1], contactPoints[2], contactPoints[3],
			contactIds[0], contactIds[1], contactIds[2], contactIds[3]
		);
	}
	// Both hulls are in the frame of A.
	inline void collideHulls(
		DenseIndex indexA, DenseIndex indexB,
		const HullView& hullA, const HullView& hullB,
		const Vec3& positionA, const Mat3& rotationA,
		AppendBuffer<CollisionData>& outCollisionData
	)
	{
		uint32_t faceA;
		const Real separationA = queryFaces(hullA, hullB, faceA);
		if (separationA > Real(0)) return;

		uint32_t faceB;
		const Real separationB = queryFaces(hullB, hullA, faceB, std::fmin(separationA + SAT_EPSILON, Real(0)));
		if (separationB > Real(0)) return;

		collideQueriedHulls(
			indexA, indexB, hullA, hullB, positionA, rotationA,
			faceA, separationA, faceB, separationB,
			outCollisionData
		);
	}

}