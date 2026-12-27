#pragma once
#include "Common.h"

namespace PS_AGONY3D::CcdDetail
{
	__forceinline Real castSphere(Vec3 start, Vec3 delta, Real deltaSquaredLength, Real radius, Real bestTime, Real skin)
	{
		const Real excessSquared = glm::dot(start, start) - radius * radius;
		const Real startDotDelta = glm::dot(start, delta);
		if (startDotDelta >= Real(0)) return NO_HIT; // Moving away.

		// Inside: moving inward by more than 'skin' is a hit at time 0.
		if (excessSquared <= Real(0))
		{
			return startDotDelta * startDotDelta > skin * skin * (excessSquared + radius * radius) ? Real(0) : NO_HIT;
		}

		// t >= excessSquared / (-2 * startDotDelta). Reject before sqrt.
		if (excessSquared >= -Real(2) * startDotDelta * bestTime)
		{
			return NO_HIT;
		}

		const Real discriminant = startDotDelta * startDotDelta - deltaSquaredLength * excessSquared;
		if (discriminant < Real(0))
		{
			return NO_HIT;
		}

		return excessSquared / (std::sqrt(discriminant) - startDotDelta);
	}

	// Earliest hit time of the core against static or sleeping collider 'colliderIndex'. Only hits earlier than 'bestTime' matter.
	inline Real castCore(
		const StaticShapes& shapes, DenseIndex colliderIndex,
		Vec3 begin, Vec3 delta, Real deltaSquaredLength,
		Real coreRadius, Real bestTime, Real skin = NO_INSIDE_HIT
	)
	{
		const Vec3 relative = begin - Vec3(shapes.posX[colliderIndex], shapes.posY[colliderIndex], shapes.posZ[colliderIndex]);

		// Into the static collider's local frame (inverse rotation).
		const Quat inverseRotation = glm::conjugate(shapes.rotation[colliderIndex]);
		const Vec3 startLocal = inverseRotation * relative;
		const Vec3 deltaLocal = inverseRotation * delta;

		const DenseIndex shapeIndex = shapes.shapeIndex[colliderIndex];
		const ColliderShapeType type = ColliderShapeType(shapes.type[colliderIndex]);
		Real result = NO_HIT;
		switch (type)
		{
		case ColliderShapeType::Sphere:
			result = castSphere(startLocal, deltaLocal, deltaSquaredLength, shapes.sphereRadius[shapeIndex] + coreRadius, bestTime, skin);
			break;
		}
		return result;
	}
}