#include "../CapsuleCollision.h"

#include "PS_AGONY3D/Geometry/HullQueries.h"

#include "Common/Profiling/TracyProfiler.h"
#include "Ecstasy/Core/Portability.h"

#include <limits>

namespace PS_AGONY3D
{
	namespace
	{
		// Parameter of the core segment point closest to the box.
		// The derivative of the squared distance is non-decreasing and linear between the slab crossings.
		Real closestParameterToBox(const Vec3& start, const Vec3& delta, const Vec3& halfExtents) noexcept
		{
			const auto derivative = [&](Real parameter)
				{
					const Vec3 point = start + delta * parameter;
					return glm::dot(delta, point - glm::clamp(point, -halfExtents, halfExtents));
				};

			Real low = Real(0);
			Real high = Real(1);
			for (int axis = 0; axis < 3; axis++)
			{
				if (std::fabs(delta[axis]) < ZERO_DIVISION_BOUNDARY_SQUARED) continue;

				const Real inverseDelta = Real(1) / delta[axis];
				for (const Real side : { -halfExtents[axis], halfExtents[axis] })
				{
					const Real crossing = (side - start[axis]) * inverseDelta;
					if (crossing <= low || crossing >= high) continue;

					if (derivative(crossing) < Real(0)) low = crossing;
					else high = crossing;
				}
			}

			const Real lowSlope = derivative(low);
			if (lowSlope >= Real(0)) return low;
			const Real highSlope = derivative(high);
			if (highSlope <= Real(0)) return high;
			return low - lowSlope * (high - low) / (highSlope - lowSlope);
		}
	}

	void NarrowPhaseCollisionDetector::collisionBoxCapsule(
		std::span<const DensePair> pairs,
		AppendBuffer<CollisionData>& outCollisionData)
	{
		TRACY_SCOPE_N("Box-capsule collision");

		const Real* ECSTASY_RESTRICT positionXPtr = colliders.worldPosX;
		const Real* ECSTASY_RESTRICT positionYPtr = colliders.worldPosY;
		const Real* ECSTASY_RESTRICT positionZPtr = colliders.worldPosZ;
		const Quat* ECSTASY_RESTRICT rotationPtr = colliders.worldRotation;
		const DenseIndex* ECSTASY_RESTRICT shapeIndexPtr = colliders.shapeIndex;

		const Real* ECSTASY_RESTRICT halfWidthPtr = boxes.halfWidth;
		const Real* ECSTASY_RESTRICT halfHeightPtr = boxes.halfHeight;
		const Real* ECSTASY_RESTRICT halfDepthPtr = boxes.halfDepth;
		const Real* ECSTASY_RESTRICT halfLengthPtr = capsules.halfLength;
		const Real* ECSTASY_RESTRICT radiusPtr = capsules.radius;

		for (auto [indexA, indexB] : pairs)
		{
			const Vec3 positionA = { positionXPtr[indexA], positionYPtr[indexA], positionZPtr[indexA] };
			const Vec3 positionB = { positionXPtr[indexB], positionYPtr[indexB], positionZPtr[indexB] };

			const DenseIndex shapeA = shapeIndexPtr[indexA];
			const DenseIndex shapeB = shapeIndexPtr[indexB];

			const Vec3 halfExtents = { halfWidthPtr[shapeA], halfHeightPtr[shapeA], halfDepthPtr[shapeA] };
			const Real halfLength = halfLengthPtr[shapeB];
			const Real radius = radiusPtr[shapeB];

			// Capsule core in the box frame.
			const Mat3 rotation = glm::mat3_cast(rotationPtr[indexA]);
			const Mat3 inverseRotation = glm::transpose(rotation);
			const Vec3 center = inverseRotation * (positionB - positionA);
			const Vec3 direction = inverseRotation * capsuleAxis(rotationPtr[indexB]);

			const Vec3 faceSeparations = glm::abs(center) - glm::abs(direction) * halfLength - halfExtents;
			int faceAxis = faceSeparations.y > faceSeparations.x ? 1 : 0;
			if (faceSeparations.z > faceSeparations[faceAxis]) faceAxis = 2;
			const Real faceSeparation = faceSeparations[faceAxis];
			if (faceSeparation >= radius) continue;

			const Vec3 start = center - direction * halfLength;
			const Vec3 delta = direction * (halfLength * Real(2));

			bool disjoint = faceSeparation > Real(0);

			// Separating axes of the box edges and the core, needed only when the faces overlap.
			Real edgeSeparation = -std::numeric_limits<Real>::max();
			Vec3 edgeNormal{ 0 };
			int edgeAxis = 0;
			if (!disjoint)
			{
				bool found = false;
				Real bestSignedSquare = 0; // Separation times its absolute value.
				Real bestSquaredLength = 1;
				Real bestSeparation = 0;
				Real bestOrientation = 1;

				// The axis is the cross product of the box axis and the core direction.
				for (int axis = 0; axis < 3; axis++)
				{
					const int sideA = (axis + 1) % 3;
					const int sideB = (axis + 2) % 3;
					const Real squaredLength = direction[sideA] * direction[sideA] + direction[sideB] * direction[sideB];
					if (squaredLength < ZERO_DIVISION_BOUNDARY) continue;

					const Real projection = direction[sideA] * center[sideB] - direction[sideB] * center[sideA];
					const Real separation = std::fabs(projection)
						- std::fabs(direction[sideB]) * halfExtents[sideA] - std::fabs(direction[sideA]) * halfExtents[sideB];
					const Real signedSquare = separation * std::fabs(separation);
					if (found && signedSquare <= bestSignedSquare * squaredLength) continue;

					found = true;
					bestSignedSquare = signedSquare / squaredLength;
					bestSquaredLength = squaredLength;
					bestSeparation = separation;
					bestOrientation = std::copysign(Real(1), projection);
					edgeAxis = axis;
				}
				if (found)
				{
					const Real inverseLength = Real(1) / std::sqrt(bestSquaredLength);
					const int sideA = (edgeAxis + 1) % 3;
					const int sideB = (edgeAxis + 2) % 3;
					edgeSeparation = bestSeparation * inverseLength;
					edgeNormal[sideA] = -direction[sideB] * bestOrientation * inverseLength;
					edgeNormal[sideB] = direction[sideA] * bestOrientation * inverseLength;
				}
				if (edgeSeparation >= radius) continue;
				disjoint = edgeSeparation > Real(0);
			}

			Vec3 closestCore{};
			Vec3 closestBox{};
			Real squaredDistance = Real(0);
			if (disjoint)
			{
				closestCore = start + delta * closestParameterToBox(start, delta, halfExtents);
				closestBox = glm::clamp(closestCore, -halfExtents, halfExtents);
				const Vec3 offset = closestCore - closestBox;
				squaredDistance = glm::dot(offset, offset);
				if (squaredDistance >= radius * radius) continue;
			}

			const Real faceReach = faceSeparation + SAT_EPSILON;
			const bool faceWins = disjoint
				? faceSeparation > Real(0) && squaredDistance <= faceReach * faceReach
				: edgeSeparation <= faceSeparation + SAT_EPSILON;

			if (faceWins)
			{
				Real enter = Real(0);
				Real exit = Real(1);
				for (int axis = 0; axis < 3; axis++)
				{
					if (axis == faceAxis) continue;

					if (std::fabs(delta[axis]) < ZERO_DIVISION_BOUNDARY_SQUARED)
					{
						if (std::fabs(start[axis]) > halfExtents[axis]) exit = -Real(1);
						continue;
					}
					const Real inverseDelta = Real(1) / delta[axis];
					const Real first = (-halfExtents[axis] - start[axis]) * inverseDelta;
					const Real second = (halfExtents[axis] - start[axis]) * inverseDelta;
					enter = std::fmax(enter, std::fmin(first, second));
					exit = std::fmin(exit, std::fmax(first, second));
				}

				Vec3 faceNormal{ 0 };
				faceNormal[faceAxis] = std::copysign(Real(1), center[faceAxis]);
				const uint32_t faceIndex = uint32_t(faceAxis * 2) + uint32_t(center[faceAxis] < Real(0));

				if (addFaceContacts(
					outCollisionData, indexA, indexB,
					faceNormal, halfExtents[faceAxis], faceIndex,
					start, delta, enter, exit, radius,
					positionA, rotation))
				{
					continue;
				}
			}

			if (disjoint)
			{
				const Real distance = std::sqrt(squaredDistance);
				if (distance < ZERO_DIVISION_BOUNDARY) continue;

				const Vec3 normal = (closestCore - closestBox) * (Real(1) / distance);

				// Box region of the closest point.
				uint32_t region = 0;
				for (int axis = 0; axis < 3; axis++)
				{
					region |= uint32_t(closestCore[axis] > halfExtents[axis]) << (axis * 2);
					region |= uint32_t(closestCore[axis] < -halfExtents[axis]) << (axis * 2 + 1);
				}

				addSingleContact(
					outCollisionData, indexA, indexB,
					rotation * normal, radius - distance,
					positionA + rotation * (closestCore - normal * radius),
					HULL_EDGE_FEATURE | region
				);
				continue;
			}

			if (edgeSeparation == -std::numeric_limits<Real>::max()) continue;

			const int sideAxisA = (edgeAxis + 1) % 3;
			const int sideAxisB = (edgeAxis + 2) % 3;
			Vec3 edgeStart{};
			edgeStart[edgeAxis] = -halfExtents[edgeAxis];
			edgeStart[sideAxisA] = std::copysign(halfExtents[sideAxisA], edgeNormal[sideAxisA]);
			edgeStart[sideAxisB] = std::copysign(halfExtents[sideAxisB], edgeNormal[sideAxisB]);
			Vec3 edgeDelta{ 0 };
			edgeDelta[edgeAxis] = halfExtents[edgeAxis] * Real(2);

			const SegmentParameters parameters = closestSegmentParameters(start, delta, edgeStart, edgeDelta);
			const uint32_t edgeId = 0x100u | uint32_t(edgeAxis << 2)
				| uint32_t(edgeNormal[sideAxisA] < Real(0)) | (uint32_t(edgeNormal[sideAxisB] < Real(0)) << 1);

			addSingleContact(
				outCollisionData, indexA, indexB,
				rotation * edgeNormal, radius - edgeSeparation,
				positionA + rotation * (start + delta * parameters.first - edgeNormal * radius),
				HULL_EDGE_FEATURE | edgeId
			);
		}
	}
}
