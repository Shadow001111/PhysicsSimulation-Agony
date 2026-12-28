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

	// Convex hull mover. 'hull' is in mover local space.
	struct MovingHull
	{
		HullView hull;
		Quat rotation;
		Real maxExtent;
	};

	// Bounding sphere reject: the closest approach of the origins exceeds the sum of both max extents.
	__forceinline bool isOutOfReach(Vec3 relative, Vec3 delta, Real deltaSquaredLength, Real combinedExtent, Real bestTime)
	{
		const Real closestTime = std::clamp(-glm::dot(relative, delta) / deltaSquaredLength, Real(0), bestTime);
		const Vec3 closest = relative + delta * closestTime;
		return glm::dot(closest, closest) > combinedExtent * combinedExtent;
	}

	// Swept separating axis test of two hulls in the static hull's frame, i.e. a ray against their Minkowski difference.
	// 'moving' is rotated into that frame but not translated, 'start' is its origin.
	inline Real sweepHulls(const HullView& fixed, const HullView& moving, Vec3 start, Vec3 delta, Real bestTime, Real skin)
	{
		Real enterTime = Real(0);
		Real exitTime = bestTime;
		// Nearest plane at the start, used when the hulls already overlap.
		Real maxGap = -std::numeric_limits<Real>::max();
		Real nearestSpeed = 0;

		const auto clip = [&](const Vec3& normal, Real gap)
			{
				const Real speed = glm::dot(normal, delta);
				if (gap > Real(0))
				{
					if (speed >= Real(0) || gap >= exitTime * -speed) return false;
					enterTime = std::fmax(enterTime, gap / -speed);
					return true;
				}
				if (gap > maxGap)
				{
					maxGap = gap;
					nearestSpeed = speed;
				}
				if (speed > Real(0)) exitTime = std::fmin(exitTime, -gap / speed);
				return true;
			};

		for (const HullPlane& plane : fixed.planes)
		{
			if (!clip(plane.normal, glm::dot(plane.normal, start) + minProjection(moving, plane.normal) - plane.offset)) return NO_HIT;
		}
		for (const HullPlane& plane : moving.planes)
		{
			const Real gap = minProjection(fixed, plane.normal) - glm::dot(plane.normal, start) - plane.offset;
			if (!clip(-plane.normal, gap)) return NO_HIT;
		}
		for (const HullEdge fixedEdge : fixed.edges)
		{
			const Vec3 normalA = fixed.planes[fixedEdge.faceA].normal;
			const Vec3 normalB = fixed.planes[fixedEdge.faceB].normal;
			const Vec3 pointA = fixed.vertices[fixedEdge.vertexA];
			const Vec3 directionA = fixed.vertices[fixedEdge.vertexB] - pointA;

			for (const HullEdge movingEdge : moving.edges)
			{
				if (!isMinkowskiFace(normalA, normalB, -moving.planes[movingEdge.faceA].normal, -moving.planes[movingEdge.faceB].normal)) continue;

				const Vec3 pointB = moving.vertices[movingEdge.vertexA];
				Vec3 axis = glm::cross(directionA, moving.vertices[movingEdge.vertexB] - pointB);
				const Real squaredLength = glm::dot(axis, axis);
				if (squaredLength < Real(1e-8)) continue;

				axis *= Real(1) / std::sqrt(squaredLength);
				if (glm::dot(axis, pointA) < Real(0)) axis = -axis;

				if (!clip(axis, glm::dot(axis, start + pointB - pointA))) return NO_HIT;
			}
		}

		if (enterTime >= exitTime) return NO_HIT;
		if (enterTime == Real(0)) return nearestSpeed < -skin ? Real(0) : NO_HIT; // Started overlapping.
		return enterTime;
	}

	// Earliest hit time of the moving hull against static or sleeping collider 'colliderIndex'. Only hits earlier than 'bestTime' matter.
	inline Real castMovingHull(
		const StaticShapes& shapes, DenseIndex colliderIndex, const MovingHull& moving,
		Vec3 begin, Vec3 delta, Real deltaSquaredLength, Real bestTime, Real skin
	)
	{
		const Vec3 relative = begin - Vec3(shapes.posX[colliderIndex], shapes.posY[colliderIndex], shapes.posZ[colliderIndex]);

		const Real combinedExtent = moving.maxExtent + shapes.maxExtent[colliderIndex];
		if (isOutOfReach(relative, delta, deltaSquaredLength, combinedExtent, bestTime)) return NO_HIT;

		const DenseIndex shapeIndex = shapes.shapeIndex[colliderIndex];
		const ColliderShapeType type = ColliderShapeType(shapes.type[colliderIndex]);
		if (type == ColliderShapeType::Sphere)
		{
			// The static sphere moves the opposite way in the mover's frame.
			const Quat inverseRotation = glm::conjugate(moving.rotation);
			return castHull(
				moving.hull, inverseRotation * -relative, inverseRotation * -delta, deltaSquaredLength,
				shapes.sphereRadius[shapeIndex], bestTime, skin
			);
		}

		const Quat inverseStatic = glm::conjugate(shapes.rotation[colliderIndex]);
		TransformedHull rotated;
		rotated.set(moving.hull, glm::mat3_cast(inverseStatic * moving.rotation), Vec3(0));

		const Vec3 start = inverseStatic * relative;
		const Vec3 deltaLocal = inverseStatic * delta;

		switch (type)
		{
		case ColliderShapeType::Box:
		{
			const BoxHull box{ Vec3(shapes.boxHalfWidth[shapeIndex], shapes.boxHalfHeight[shapeIndex], shapes.boxHalfDepth[shapeIndex]) };
			return sweepHulls(box.view(), rotated.hull, start, deltaLocal, bestTime, skin);
		}
		case ColliderShapeType::Polyhedron:
			return sweepHulls(shapes.polyhedra[shapeIndex].view(), rotated.hull, start, deltaLocal, bestTime, skin);
		default:
			return NO_HIT;
		}
	}

	// Earliest hit time of the moving box against static or sleeping collider 'colliderIndex'. Only hits earlier than 'bestTime' matter.
	inline Real castMovingBox(
		const StaticShapes& shapes, DenseIndex colliderIndex, const MovingBox& moving,
		Vec3 begin, Vec3 delta, Real deltaSquaredLength, Real bestTime, Real skin
	)
	{
		const Vec3 relative = begin - Vec3(shapes.posX[colliderIndex], shapes.posY[colliderIndex], shapes.posZ[colliderIndex]);

		const Real combinedExtent = moving.maxExtent + shapes.maxExtent[colliderIndex];
		if (isOutOfReach(relative, delta, deltaSquaredLength, combinedExtent, bestTime)) return NO_HIT;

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
		case ColliderShapeType::Polyhedron:
		{
			const BoxHull box{ moving.halfExtents };
			return castMovingHull(shapes, colliderIndex, { box.view(), moving.rotation, moving.maxExtent }, begin, delta, deltaSquaredLength, bestTime, skin);
		}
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
