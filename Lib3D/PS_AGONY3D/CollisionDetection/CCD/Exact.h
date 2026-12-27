#pragma once
#include "Core.h"

#include <algorithm>
#include <limits>

namespace PS_AGONY3D::CcdDetail
{
	// Box mover, in world space.
	struct MovingBox
	{
		Vec3 halfExtents;
		Quat rotation;
		Real maxExtent;
	};

	// Earliest hit time of the moving box against static or sleeping collider 'colliderIndex'. Only hits earlier than 'bestTime' matter.
	inline Real castMovingBox(
		const StaticShapes& shapes, DenseIndex colliderIndex, const MovingBox& moving,
		Vec3 begin, Vec3 delta, Real deltaSquaredLength, Real bestTime, Real skin
	)
	{
		const Vec3 relative = begin - Vec3(shapes.posX[colliderIndex], shapes.posY[colliderIndex], shapes.posZ[colliderIndex]);

		// Bounding sphere reject: the closest approach of the origins exceeds the sum of both max extents.
		const Real combinedExtent = moving.maxExtent + shapes.maxExtent[colliderIndex];
		const Real closestTime = std::clamp(-glm::dot(relative, delta) / deltaSquaredLength, Real(0), bestTime);
		const Vec3 closest = relative + delta * closestTime;
		if (glm::dot(closest, closest) > combinedExtent * combinedExtent) return NO_HIT;

		const DenseIndex shapeIndex = shapes.shapeIndex[colliderIndex];
		switch (ColliderShapeType(shapes.type[colliderIndex]))
		{
		case ColliderShapeType::Sphere:
		{
			// The static sphere moves the opposite way in the mover's frame.
			const Quat inverseRotation = glm::conjugate(moving.rotation);
			return castBox(
				inverseRotation * -relative, inverseRotation * -delta, deltaSquaredLength,
				moving.halfExtents, shapes.sphereRadius[shapeIndex], bestTime, skin
			);
		}
		case ColliderShapeType::Box:
			break;
		default:
			return NO_HIT;
		}

		// Swept separating axis test over the 15 box axes.
		const Vec3 staticHalf{ shapes.boxHalfWidth[shapeIndex], shapes.boxHalfHeight[shapeIndex], shapes.boxHalfDepth[shapeIndex] };
		const Mat3 staticAxes = glm::mat3_cast(shapes.rotation[colliderIndex]);
		const Mat3 movingAxes = glm::mat3_cast(moving.rotation);

		Real enterTime = Real(0);
		Real exitTime = bestTime;
		// Nearest axis at the start, used when the boxes already overlap.
		Real minOverlap = std::numeric_limits<Real>::max();
		Real nearestSpeed = 0;

		for (int axisIndex = 0; axisIndex < 15; axisIndex++)
		{
			Vec3 axis;
			if (axisIndex < 3) axis = staticAxes[axisIndex];
			else if (axisIndex < 6) axis = movingAxes[axisIndex - 3];
			else
			{
				axis = glm::cross(staticAxes[(axisIndex - 6) / 3], movingAxes[(axisIndex - 6) % 3]);
				const Real squaredLength = glm::dot(axis, axis);
				if (squaredLength < Real(1e-8)) continue;
				axis *= Real(1) / std::sqrt(squaredLength);
			}

			Real radiusSum = 0;
			for (int k = 0; k < 3; k++)
			{
				radiusSum += staticHalf[k] * std::fabs(glm::dot(staticAxes[k], axis))
					+ moving.halfExtents[k] * std::fabs(glm::dot(movingAxes[k], axis));
			}

			// Mirrored, so the start distance is positive: speed < 0 approaches.
			const Real signedDistance = glm::dot(relative, axis);
			const Real distance = std::fabs(signedDistance);
			const Real speed = glm::dot(delta, axis) * std::copysign(Real(1), signedDistance);
			const Real gap = distance - radiusSum;

			if (gap > Real(0))
			{
				if (speed >= Real(0) || gap >= exitTime * -speed) return NO_HIT;
				enterTime = std::fmax(enterTime, gap / -speed);
			}
			else if (-gap < minOverlap)
			{
				minOverlap = -gap;
				nearestSpeed = speed;
			}

			// Time at which the other side of the interval is left.
			if (speed < Real(0)) exitTime = std::fmin(exitTime, (distance + radiusSum) / -speed);
			else if (speed > Real(0)) exitTime = std::fmin(exitTime, -gap / speed);
		}

		if (enterTime >= exitTime) return NO_HIT;
		if (enterTime == Real(0)) return nearestSpeed < -skin ? Real(0) : NO_HIT; // Started overlapping.
		return enterTime;
	}
}
