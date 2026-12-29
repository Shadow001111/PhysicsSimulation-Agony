#include "../CapsuleCollision.h"

#include "Common/Profiling/TracyProfiler.h"
#include "Ecstasy/Core/Portability.h"

#include <limits>

namespace PS_AGONY3D
{
	void NarrowPhaseCollisionDetector::collisionCapsuleCapsule(
		std::span<const DensePair> pairs,
		AppendBuffer<CollisionData>& outCollisionData)
	{
		TRACY_SCOPE_N("Capsule-capsule collision");

		const Real* ECSTASY_RESTRICT positionXPtr = colliders.worldPosX;
		const Real* ECSTASY_RESTRICT positionYPtr = colliders.worldPosY;
		const Real* ECSTASY_RESTRICT positionZPtr = colliders.worldPosZ;
		const Quat* ECSTASY_RESTRICT rotationPtr = colliders.worldRotation;
		const DenseIndex* ECSTASY_RESTRICT shapeIndexPtr = colliders.shapeIndex;

		const Real* ECSTASY_RESTRICT halfLengthPtr = capsules.halfLength;
		const Real* ECSTASY_RESTRICT radiusPtr = capsules.radius;

		for (auto [indexA, indexB] : pairs)
		{
			const Vec3 positionA = { positionXPtr[indexA], positionYPtr[indexA], positionZPtr[indexA] };
			const Vec3 positionB = { positionXPtr[indexB], positionYPtr[indexB], positionZPtr[indexB] };

			const DenseIndex shapeA = shapeIndexPtr[indexA];
			const DenseIndex shapeB = shapeIndexPtr[indexB];

			const Real halfLengthA = halfLengthPtr[shapeA];
			const Real halfLengthB = halfLengthPtr[shapeB];
			const Real radiusA = radiusPtr[shapeA];
			const Real radiusSum = radiusA + radiusPtr[shapeB];

			const Vec3 centerDelta = positionB - positionA;

			// Bounding sphere rejection.
			const Real reach = halfLengthA + halfLengthB + radiusSum;
			if (glm::dot(centerDelta, centerDelta) >= reach * reach) continue;

			const Vec3 axisA = capsuleAxis(rotationPtr[indexA]);
			const Vec3 axisB = capsuleAxis(rotationPtr[indexB]);

			// Closest points of the two core segments, parametrized from their centers.
			const Real axesDot = glm::dot(axisA, axisB);
			const Real centerAlongA = glm::dot(centerDelta, axisA);
			const Real centerAlongB = glm::dot(centerDelta, axisB);
			const Real sinSquared = Real(1) - axesDot * axesDot;
			const bool parallel = sinSquared < CAPSULE_PARALLEL_SIN_SQUARED;

			// Overlap of the segments along axisA (meaningful only when parallel).
			const Real extentB = std::fabs(axesDot) * halfLengthB;
			const Real overlapLow = std::fmax(-halfLengthA, centerAlongA - extentB);
			const Real overlapHigh = std::fmin(halfLengthA, centerAlongA + extentB);
			const bool hasOverlap = parallel && (overlapHigh - overlapLow >= ZERO_DIVISION_BOUNDARY);

			Real alongA, alongB;
			if (hasOverlap)
			{
				alongA = Real(0.5) * (overlapLow + overlapHigh);
				alongB = std::clamp(axesDot * alongA - centerAlongB, -halfLengthB, halfLengthB);
			}
			else
			{
				alongA = parallel ? Real(0) : std::clamp((centerAlongA - axesDot * centerAlongB) / sinSquared, -halfLengthA, halfLengthA);
				alongB = std::clamp(axesDot * alongA - centerAlongB, -halfLengthB, halfLengthB);
				alongA = std::clamp(axesDot * alongB + centerAlongA, -halfLengthA, halfLengthA);
			}

			const Vec3 pointA = positionA + axisA * alongA;
			const Vec3 delta = positionB + axisB * alongB - pointA;
			const Real squaredDistance = glm::dot(delta, delta);
			if (squaredDistance >= radiusSum * radiusSum) continue;

			Vec3 normal;
			Real depth;
			if (squaredDistance >= ZERO_DIVISION_BOUNDARY_SQUARED)
			{
				const Real distance = std::sqrt(squaredDistance);
				normal = delta * (Real(1) / distance);
				depth = radiusSum - distance;
			}
			else [[unlikely]]
			{
				// Core segments intersect.
				const Vec3 side = glm::cross(axisA, axisB);
				const Real sideLength = glm::length(side);
				normal = sideLength > ZERO_DIVISION_BOUNDARY ? side * (Real(1) / sideLength) : anyPerpendicular(axisA);
				if (glm::dot(normal, centerDelta) < Real(0)) normal = -normal;
				depth = radiusSum;
			}

			Vec3 contactPoints[2]{};
			uint32_t contactIds[2]{};
			uint32_t contactCount = 0;

			if (hasOverlap)
			{
				// Side by side: one contact at each end of the overlap, if within reach.
				const Real ends[2] = { overlapLow, overlapHigh };
				Real minGap = std::numeric_limits<Real>::max();

				for (uint32_t i = 0; i < 2; i++)
				{
					const Vec3 point = positionA + axisA * ends[i];
					const Vec3 offset = point - positionB;
					const Real gap = glm::length(offset - axisB * glm::dot(offset, axisB));
					if (gap >= radiusSum) continue;

					contactPoints[contactCount] = point + normal * radiusA;
					contactIds[contactCount] = i;
					contactCount++;
					minGap = std::fmin(minGap, gap);
				}
				if (contactCount != 0) depth = radiusSum - minGap;
			}

			if (contactCount == 0)
			{
				contactPoints[0] = pointA + normal * radiusA;
				contactIds[0] = 2;
				contactCount = 1;
			}

			outCollisionData.emplace_back(
				indexA, indexB,
				normal,
				depth,
				contactCount,
				contactPoints[0], contactPoints[1], Vec3(), Vec3(),
				contactIds[0], contactIds[1], 0, 0
			);
		}
	}
}
