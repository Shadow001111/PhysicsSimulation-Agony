#include "../NarrowPhaseCollisionDetector.h"
#include "../Constants.h"
#include "../HelperMethods.h"

#include "Common/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

#include <limits>

namespace PS_AGONY3D
{
	// SAT axes: 0-2 faces of A, 3-5 faces of B, 6-14 edge pairs (6 + 3 * edgeA + edgeB).
	void NarrowPhaseCollisionDetector::collisionBoxBox(
		std::span<const DensePair> pairs,
		AppendBuffer<CollisionData>& outCollisionData)
	{
		TRACY_SCOPE_N("Box-box collision");

		const Real* ECSTASY_RESTRICT positionXPtr = colliders.worldPosX;
		const Real* ECSTASY_RESTRICT positionYPtr = colliders.worldPosY;
		const Real* ECSTASY_RESTRICT positionZPtr = colliders.worldPosZ;
		const Quat* ECSTASY_RESTRICT rotationPtr = colliders.worldRotation;
		const DenseIndex* ECSTASY_RESTRICT shapeIndexPtr = colliders.shapeIndex;

		const Real* ECSTASY_RESTRICT halfWidthPtr = boxes.halfWidth;
		const Real* ECSTASY_RESTRICT halfHeightPtr = boxes.halfHeight;
		const Real* ECSTASY_RESTRICT halfDepthPtr = boxes.halfDepth;

		for (auto [indexA, indexB] : pairs)
		{
			const Vec3 positionA = { positionXPtr[indexA], positionYPtr[indexA], positionZPtr[indexA] };
			const Vec3 positionB = { positionXPtr[indexB], positionYPtr[indexB], positionZPtr[indexB] };

			const DenseIndex shapeA = shapeIndexPtr[indexA];
			const DenseIndex shapeB = shapeIndexPtr[indexB];

			const Vec3 halfA = { halfWidthPtr[shapeA], halfHeightPtr[shapeA], halfDepthPtr[shapeA] };
			const Vec3 halfB = { halfWidthPtr[shapeB], halfHeightPtr[shapeB], halfDepthPtr[shapeB] };

			// Columns are the box axes in world space.
			const Mat3 axesA = glm::mat3_cast(rotationPtr[indexA]);
			const Mat3 axesB = glm::mat3_cast(rotationPtr[indexB]);

			const Vec3 centerDelta = positionB - positionA;

			Real absDot[3][3];
			for (int i = 0; i < 3; i++)
			{
				for (int j = 0; j < 3; j++)
				{
					absDot[i][j] = std::fabs(glm::dot(axesA[i], axesB[j]));
				}
			}

			// Face axes. Lowest index wins ties.
			Real depth = std::numeric_limits<Real>::max();
			uint32_t bestAxis = 0;
			bool separated = false;
			for (int i = 0; i < 3 && !separated; i++)
			{
				const Real overlap = halfA[i] + absDot[i][0] * halfB.x + absDot[i][1] * halfB.y + absDot[i][2] * halfB.z
					- std::fabs(glm::dot(centerDelta, axesA[i]));
				separated = overlap < 0;
				if (overlap < depth)
				{
					depth = overlap;
					bestAxis = uint32_t(i);
				}
			}
			for (int j = 0; j < 3 && !separated; j++)
			{
				const Real overlap = halfB[j] + absDot[0][j] * halfA.x + absDot[1][j] * halfA.y + absDot[2][j] * halfA.z
					- std::fabs(glm::dot(centerDelta, axesB[j]));
				separated = overlap < 0;
				if (overlap < depth)
				{
					depth = overlap;
					bestAxis = uint32_t(3 + j);
				}
			}

			// Edge axes. One has to beat the faces by SAT_EPSILON, so resting boxes keep a face manifold.
			Real edgeDepth = std::numeric_limits<Real>::max();
			uint32_t edgeAxis = 0;
			Vec3 edgeNormal{ 0 };
			for (int i = 0; i < 3 && !separated; i++)
			{
				for (int j = 0; j < 3; j++)
				{
					Vec3 axis = glm::cross(axesA[i], axesB[j]);
					const Real squaredLength = glm::dot(axis, axis);
					if (squaredLength < ZERO_DIVISION_BOUNDARY_SQUARED) continue; // Parallel edges: covered by faces.
					axis *= Real(1) / std::sqrt(squaredLength);

					Real radiusSum = 0;
					for (int k = 0; k < 3; k++)
					{
						radiusSum += halfA[k] * std::fabs(glm::dot(axesA[k], axis)) + halfB[k] * std::fabs(glm::dot(axesB[k], axis));
					}

					const Real overlap = radiusSum - std::fabs(glm::dot(centerDelta, axis));
					if (overlap < 0)
					{
						separated = true;
						break;
					}
					if (overlap < edgeDepth)
					{
						edgeDepth = overlap;
						edgeAxis = uint32_t(6 + 3 * i + j);
						edgeNormal = axis;
					}
				}
			}
			if (separated) continue;

			if (edgeDepth + SAT_EPSILON < depth)
			{
				const int edgeA = int(edgeAxis - 6) / 3;
				const int edgeB = int(edgeAxis - 6) % 3;
				const Vec3 normal = glm::dot(centerDelta, edgeNormal) < 0 ? -edgeNormal : edgeNormal;

				// Centers of the two touching edges.
				Vec3 pointA = positionA;
				Vec3 pointB = positionB;
				for (int k = 0; k < 3; k++)
				{
					if (k != edgeA) pointA += axesA[k] * std::copysign(halfA[k], glm::dot(axesA[k], normal));
					if (k != edgeB) pointB -= axesB[k] * std::copysign(halfB[k], glm::dot(axesB[k], normal));
				}

				// Closest points of the two edge segments. The edges are not parallel here.
				const Vec3 directionA = axesA[edgeA];
				const Vec3 directionB = axesB[edgeB];
				const Vec3 offset = pointA - pointB;
				const Real cosine = glm::dot(directionA, directionB);
				const Real offsetOnA = glm::dot(directionA, offset);
				const Real offsetOnB = glm::dot(directionB, offset);

				Real timeA = glm::clamp((cosine * offsetOnB - offsetOnA) / (Real(1) - cosine * cosine), -halfA[edgeA], halfA[edgeA]);
				const Real timeB = glm::clamp(cosine * timeA + offsetOnB, -halfB[edgeB], halfB[edgeB]);

				outCollisionData.emplace_back(
					indexA, indexB,
					normal,
					edgeDepth,
					1,
					pointB + directionB * timeB, Vec3(), Vec3(), Vec3(),
					edgeAxis << 8, 0, 0, 0
				);
				continue;
			}

			// Face contact.
			const bool refIsA = bestAxis < 3;
			const int refAxis = int(bestAxis % 3);

			const Vec3 positionRef = refIsA ? positionA : positionB;
			const Vec3 positionInc = refIsA ? positionB : positionA;
			const Vec3 halfRef = refIsA ? halfA : halfB;
			const Vec3 halfInc = refIsA ? halfB : halfA;
			const Mat3& axesRef = refIsA ? axesA : axesB;
			const Mat3& axesInc = refIsA ? axesB : axesA;

			// Points from the reference box towards the incident box.
			const Vec3 refNormal = glm::dot(positionInc - positionRef, axesRef[refAxis]) < 0 ? -axesRef[refAxis] : axesRef[refAxis];
			const Vec3 normal = refIsA ? refNormal : -refNormal;
			const Vec3 refFaceCenter = positionRef + refNormal * halfRef[refAxis];

			// Incident face: the most anti-parallel one.
			int incAxis = 0;
			Real incDot = glm::dot(axesInc[0], refNormal);
			for (int k = 1; k < 3; k++)
			{
				const Real dot = glm::dot(axesInc[k], refNormal);
				if (std::fabs(dot) > std::fabs(incDot))
				{
					incDot = dot;
					incAxis = k;
				}
			}
			const Vec3 faceCenter = positionInc + axesInc[incAxis] * (-std::copysign(Real(1), incDot) * halfInc[incAxis]);
			const int incU = (incAxis + 1) % 3;
			const int incV = (incAxis + 2) % 3;
			const Vec3 edgeU = axesInc[incU] * halfInc[incU];
			const Vec3 edgeV = axesInc[incV] * halfInc[incV];

			ClipVertex polygonA[MAX_CLIPPED_VERTICES] = {
				{ faceCenter + edgeU + edgeV, 0, 0 },
				{ faceCenter - edgeU + edgeV, 1, 1 },
				{ faceCenter - edgeU - edgeV, 2, 2 },
				{ faceCenter + edgeU - edgeV, 3, 3 }
			};
			ClipVertex polygonB[MAX_CLIPPED_VERTICES];

			// Clip against the side planes of the reference face.
			const int refU = (refAxis + 1) % 3;
			const int refV = (refAxis + 2) % 3;
			const Vec3 sideU = axesRef[refU] * halfRef[refU];
			const Vec3 sideV = axesRef[refV] * halfRef[refV];

			uint32_t count = clipPolygon(polygonA, 4, polygonB, refFaceCenter + sideU, -axesRef[refU], 0);
			count = clipPolygon(polygonB, count, polygonA, refFaceCenter - sideU, axesRef[refU], 1);
			count = clipPolygon(polygonA, count, polygonB, refFaceCenter + sideV, -axesRef[refV], 2);
			count = clipPolygon(polygonB, count, polygonA, refFaceCenter - sideV, axesRef[refV], 3);

			// Keep points below the reference face.
			Vec3 candidates[MAX_CLIPPED_VERTICES];
			uint32_t candidateIds[MAX_CLIPPED_VERTICES];
			uint32_t candidateCount = 0;
			const Real refPlaneDist = glm::dot(refFaceCenter, refNormal);
			const uint32_t contactIdBase = bestAxis << 8;
			for (uint32_t i = 0; i < count; i++)
			{
				if (glm::dot(polygonA[i].point, refNormal) <= refPlaneDist + SAT_EPSILON)
				{
					candidates[candidateCount] = polygonA[i].point;
					candidateIds[candidateCount] = contactIdBase | polygonA[i].id;
					candidateCount++;
				}
			}
			if (candidateCount == 0) continue;

			uint32_t selected[MAX_CONTACTS_PER_MANIFOLD] = { 0, 1, 2, 3 };
			uint32_t contactCount = candidateCount;
			if (candidateCount > MAX_CONTACTS_PER_MANIFOLD)
			{
				// Deepest point, the farthest from it, then the largest area on each side of that line.
				uint32_t first = 0;
				for (uint32_t i = 1; i < candidateCount; i++)
				{
					if (glm::dot(candidates[i], refNormal) < glm::dot(candidates[first], refNormal) - SAT_EPSILON) first = i;
				}

				uint32_t second = first;
				Real farthest = 0;
				for (uint32_t i = 0; i < candidateCount; i++)
				{
					const Vec3 delta = candidates[i] - candidates[first];
					if (glm::dot(delta, delta) > farthest)
					{
						farthest = glm::dot(delta, delta);
						second = i;
					}
				}

				uint32_t third = first, fourth = first;
				Real maxArea = 0, minArea = 0;
				for (uint32_t i = 0; i < candidateCount; i++)
				{
					const Real area = glm::dot(glm::cross(candidates[second] - candidates[first], candidates[i] - candidates[first]), refNormal);
					if (area > maxArea)
					{
						maxArea = area;
						third = i;
					}
					if (area < minArea)
					{
						minArea = area;
						fourth = i;
					}
				}

				contactCount = 0;
				selected[contactCount++] = first;
				if (second != first) selected[contactCount++] = second;
				if (third != first) selected[contactCount++] = third;
				if (fourth != first) selected[contactCount++] = fourth;
			}

			Vec3 contactPoints[MAX_CONTACTS_PER_MANIFOLD]{};
			uint32_t contactIds[MAX_CONTACTS_PER_MANIFOLD]{};
			for (uint32_t i = 0; i < contactCount; i++)
			{
				contactPoints[i] = candidates[selected[i]];
				contactIds[i] = candidateIds[selected[i]];
			}

			outCollisionData.emplace_back(
				indexA, indexB,
				normal,
				depth,
				contactCount,
				contactPoints[0], contactPoints[1], contactPoints[2], contactPoints[3],
				contactIds[0], contactIds[1], contactIds[2], contactIds[3]
			);
		}
	}
}
