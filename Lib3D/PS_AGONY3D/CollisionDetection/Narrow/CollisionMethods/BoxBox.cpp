#include "../NarrowPhaseCollisionDetector.h"
#include "../Constants.h"
#include "../HelperMethods.h"

#include "Common/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

#include <limits>

namespace PS_AGONY3D
{
	namespace
	{
		// Clips a face polygon in reference space, keeping side * point[AXIS] <= limit. Returns the new vertex count.
		template <int AXIS>
		[[nodiscard]] inline uint32_t clipFaceSide(
			const ClipVertex* input,
			uint32_t count,
			ClipVertex* output,
			Real side,
			Real limit,
			uint32_t planeIndex
		)
		{
			if (count == 0) return 0;

			uint32_t outputCount = 0;
			Real startDistance = limit - side * input[0].point[AXIS];
			for (uint32_t i = 0; i < count && outputCount < 8; i++)
			{
				const ClipVertex& start = input[i];
				const ClipVertex& end = input[i + 1 == count ? 0 : i + 1];
				const Real endDistance = limit - side * end.point[AXIS];

				if (startDistance >= 0)
				{
					output[outputCount++] = start;
				}
				if ((startDistance >= 0) != (endDistance >= 0) && outputCount < 8)
				{
					const Real t = startDistance / (startDistance - endDistance);
					// Leaving: the polygon continues along the plane. Entering: along the cut edge.
					output[outputCount++] = {
						start.point + (end.point - start.point) * t,
						8 + start.edge * 4 + planeIndex,
						startDistance >= 0 ? 4 + planeIndex : start.edge
					};
				}
				startDistance = endDistance;
			}
			return outputCount;
		}
	}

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

			// B's axes and the center delta in A's local space.
			Real relative[3][3];
			Real absRelative[3][3];
			for (int i = 0; i < 3; i++)
			{
				for (int j = 0; j < 3; j++)
				{
					relative[i][j] = glm::dot(axesA[i], axesB[j]);
					absRelative[i][j] = std::fabs(relative[i][j]);
				}
			}
			const Vec3 localDelta = { glm::dot(centerDelta, axesA[0]), glm::dot(centerDelta, axesA[1]), glm::dot(centerDelta, axesA[2]) };

			// Face axes. Lowest index wins ties.
			Real depth = std::numeric_limits<Real>::max();
			uint32_t bestAxis = 0;
			bool separated = false;
			for (int i = 0; i < 3 && !separated; i++)
			{
				const Real overlap = halfA[i] + absRelative[i][0] * halfB.x + absRelative[i][1] * halfB.y + absRelative[i][2] * halfB.z
					- std::fabs(localDelta[i]);
				separated = overlap < 0;
				if (overlap < depth)
				{
					depth = overlap;
					bestAxis = uint32_t(i);
				}
			}
			for (int j = 0; j < 3 && !separated; j++)
			{
				const Real overlap = halfB[j] + absRelative[0][j] * halfA.x + absRelative[1][j] * halfA.y + absRelative[2][j] * halfA.z
					- std::fabs(glm::dot(centerDelta, axesB[j]));
				separated = overlap < 0;
				if (overlap < depth)
				{
					depth = overlap;
					bestAxis = uint32_t(3 + j);
				}
			}

			// Edge axes. One has to beat the faces by SAT_EPSILON, so resting boxes keep a face manifold.
			// Depths are compared as squared overlap over squared axis length.
			Real edgeSquaredOverlap = 1;
			Real edgeSquaredLength = 0;
			int edgeA = 0;
			int edgeB = 0;
			for (int i = 0; i < 3 && !separated; i++)
			{
				const int i1 = (i + 1) % 3;
				const int i2 = (i + 2) % 3;
				for (int j = 0; j < 3; j++)
				{
					const int j1 = (j + 1) % 3;
					const int j2 = (j + 2) % 3;

					const Real squaredLength = relative[i1][j] * relative[i1][j] + relative[i2][j] * relative[i2][j];
					if (squaredLength < ZERO_DIVISION_BOUNDARY_SQUARED) continue; // Parallel edges: covered by faces.

					const Real radiusSum = halfA[i1] * absRelative[i2][j] + halfA[i2] * absRelative[i1][j]
						+ halfB[j1] * absRelative[i][j2] + halfB[j2] * absRelative[i][j1];
					const Real overlap = radiusSum - std::fabs(localDelta[i2] * relative[i1][j] - localDelta[i1] * relative[i2][j]);
					if (overlap < 0)
					{
						separated = true;
						break;
					}
					if (overlap * overlap * edgeSquaredLength < edgeSquaredOverlap * squaredLength)
					{
						edgeSquaredOverlap = overlap * overlap;
						edgeSquaredLength = squaredLength;
						edgeA = i;
						edgeB = j;
					}
				}
			}
			if (separated) continue;

			const Real edgeThreshold = depth - SAT_EPSILON;
			if (edgeThreshold > 0 && edgeSquaredOverlap < edgeThreshold * edgeThreshold * edgeSquaredLength)
			{
				const Real inverseLength = Real(1) / std::sqrt(edgeSquaredLength);
				const Real edgeDepth = std::sqrt(edgeSquaredOverlap) * inverseLength;
				const Vec3 edgeNormal = glm::cross(axesA[edgeA], axesB[edgeB]) * inverseLength;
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
					((edgeA * 3 + edgeB) + 6) << 8, 0, 0, 0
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

			// Incident face in reference face space: x and y along the sides, z along the normal.
			const int refU = (refAxis + 1) % 3;
			const int refV = (refAxis + 2) % 3;
			const Vec3 axisU = axesRef[refU];
			const Vec3 axisV = axesRef[refV];
			const Real limitU = halfRef[refU];
			const Real limitV = halfRef[refV];

			const Vec3 centerOffset = faceCenter - refFaceCenter;
			const Vec3 localCenter = { glm::dot(centerOffset, axisU), glm::dot(centerOffset, axisV), glm::dot(centerOffset, refNormal) };
			const Vec3 localEdgeU = { glm::dot(edgeU, axisU), glm::dot(edgeU, axisV), glm::dot(edgeU, refNormal) };
			const Vec3 localEdgeV = { glm::dot(edgeV, axisU), glm::dot(edgeV, axisV), glm::dot(edgeV, refNormal) };

			ClipVertex polygonA[8] = {
				{ localCenter + localEdgeU + localEdgeV, 0, 0 },
				{ localCenter - localEdgeU + localEdgeV, 1, 1 },
				{ localCenter - localEdgeU - localEdgeV, 2, 2 },
				{ localCenter + localEdgeU - localEdgeV, 3, 3 }
			};
			uint32_t count = 4;

			// Clip only if the incident face crosses a side of the reference face.
			const bool crossesU = std::fabs(localCenter.x) + std::fabs(localEdgeU.x) + std::fabs(localEdgeV.x) > limitU;
			const bool crossesV = std::fabs(localCenter.y) + std::fabs(localEdgeU.y) + std::fabs(localEdgeV.y) > limitV;
			if (crossesU || crossesV)
			{
				ClipVertex polygonB[8];
				count = clipFaceSide<0>(polygonA, count, polygonB, Real(1), limitU, 0);
				count = clipFaceSide<0>(polygonB, count, polygonA, Real(-1), limitU, 1);
				count = clipFaceSide<1>(polygonA, count, polygonB, Real(1), limitV, 2);
				count = clipFaceSide<1>(polygonB, count, polygonA, Real(-1), limitV, 3);
			}

			// Keep points below the reference face.
			Vec3 candidates[8];
			uint32_t candidateIds[8];
			uint32_t candidateCount = 0;
			const uint32_t contactIdBase = bestAxis << 8;
			for (uint32_t i = 0; i < count; i++)
			{
				const Vec3& point = polygonA[i].point;
				if (point.z <= SAT_EPSILON)
				{
					candidates[candidateCount] = refFaceCenter + axisU * point.x + axisV * point.y + refNormal * point.z;
					candidateIds[candidateCount] = contactIdBase | polygonA[i].id;
					candidateCount++;
				}
			}
			if (candidateCount == 0) continue;

			uint32_t selected[MAX_CONTACTS_PER_MANIFOLD];
			const uint32_t contactCount = reduceContacts(candidates, candidateCount, refNormal, selected);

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
