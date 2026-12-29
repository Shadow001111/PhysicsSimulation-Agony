#pragma once
#include "Common/Types/FloatingPoint.h"

#include <algorithm>

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	// Capsule axis in world space: its local +Y.
	inline Vec3 capsuleAxis(const Quat& rotation) noexcept
	{
		return rotation * Vec3(0, 1, 0);
	}

	// Parameter in [0, 1] of the closest point of the segment to 'point'.
	inline Real closestSegmentParameter(const Vec3& start, const Vec3& delta, const Vec3& point) noexcept
	{
		const Real squaredLength = glm::dot(delta, delta);
		if (squaredLength <= Real(0))
		{
			return Real(0);
		}
		return std::clamp(glm::dot(point - start, delta) / squaredLength, Real(0), Real(1));
	}

	struct SegmentParameters
	{
		Real first;
		Real second;
	};

	// Parameters in [0, 1] of the closest points of two segments.
	inline SegmentParameters closestSegmentParameters(
		const Vec3& startA, const Vec3& deltaA,
		const Vec3& startB, const Vec3& deltaB
	) noexcept
	{
		const Real lengthA = glm::dot(deltaA, deltaA);
		const Real lengthB = glm::dot(deltaB, deltaB);
		const Real mixed = glm::dot(deltaA, deltaB);
		const Real determinant = lengthA * lengthB - mixed * mixed;

		Real parameterA = Real(0);
		if (determinant > Real(1e-6) * lengthA * lengthB)
		{
			const Vec3 offset = startA - startB;
			parameterA = std::clamp((mixed * glm::dot(deltaB, offset) - glm::dot(deltaA, offset) * lengthB) / determinant, Real(0), Real(1));
		}

		const Real parameterB = closestSegmentParameter(startB, deltaB, startA + deltaA * parameterA);
		parameterA = closestSegmentParameter(startA, deltaA, startB + deltaB * parameterB);
		return { parameterA, parameterB };
	}
}
