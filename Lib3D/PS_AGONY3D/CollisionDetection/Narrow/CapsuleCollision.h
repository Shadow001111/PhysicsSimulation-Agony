#pragma once
#include "NarrowPhaseCollisionDetector.h"
#include "Constants.h"

#include "PS_AGONY3D/Geometry/SegmentQueries.h"

#include <cmath>

namespace PS_AGONY3D
{
	// Unit vector perpendicular to the unit vector.
	inline Vec3 anyPerpendicular(const Vec3& direction) noexcept
	{
		const Vec3 helper = std::fabs(direction.x) < Real(0.7) ? Vec3(1, 0, 0) : Vec3(0, 0, 1);
		return glm::normalize(glm::cross(direction, helper));
	}

	inline void addSingleContact(
		AppendBuffer<CollisionData>& outCollisionData,
		DenseIndex indexA, DenseIndex indexB,
		const Vec3& normal, Real depth, const Vec3& point, uint32_t contactId
	)
	{
		outCollisionData.emplace_back(
			indexA, indexB,
			normal,
			depth,
			1,
			point, Vec3(), Vec3(), Vec3(),
			contactId, 0, 0, 0
		);
	}

	// Contacts of a capsule core lying over a face, clipped to the range [enter, exit] of the face prism.
	// Everything but 'normal' and the face is in the frame of the hull. False if nothing is within reach.
	inline bool addFaceContacts(
		AppendBuffer<CollisionData>& outCollisionData,
		DenseIndex indexA, DenseIndex indexB,
		const Vec3& faceNormal, Real faceOffset, uint32_t faceIndex,
		const Vec3& start, const Vec3& delta, Real enter, Real exit, Real radius,
		const Vec3& position, const Mat3& rotation
	)
	{
		if (enter > exit)
		{
			return false;
		}

		const Real parameters[2] = { enter, exit };
		const bool isPoint = (exit - enter) * (exit - enter) * glm::dot(delta, delta) < ZERO_DIVISION_BOUNDARY_SQUARED;

		Vec3 points[2]{};
		uint32_t contactIds[2]{};
		uint32_t contactCount = 0;
		Real minDistance = radius;

		for (uint32_t i = 0; i < (isPoint ? 1u : 2u); i++)
		{
			const Vec3 corePoint = start + delta * parameters[i];
			const Real distance = glm::dot(faceNormal, corePoint) - faceOffset;
			if (distance >= radius)
			{
				continue;
			}

			points[contactCount] = position + rotation * (corePoint - faceNormal * radius);
			contactIds[contactCount] = (faceIndex << 2) | i;
			contactCount++;
			minDistance = std::fmin(minDistance, distance);
		}

		if (contactCount == 0)
		{
			return false;
		}

		outCollisionData.emplace_back(
			indexA, indexB,
			rotation * faceNormal,
			radius - minDistance,
			contactCount,
			points[0], points[1], Vec3(), Vec3(),
			contactIds[0], contactIds[1], 0, 0
		);
		return true;
	}
}
