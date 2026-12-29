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

	// Capsule mover, in world space. The core goes from -halfAxis to +halfAxis.
	struct MovingCapsule
	{
		Vec3 halfAxis;
		Real radius;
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

	// Ray against the inner part of a parallelogram face grown by 'radius'. Its edges are cast separately.
	inline Real castParallelogramFace(Vec3 start, Vec3 delta, Vec3 corner, Vec3 sideA, Vec3 sideB, Real radius, Real bestTime)
	{
		Vec3 normal = glm::cross(sideA, sideB);
		const Real squaredArea = glm::dot(normal, normal);
		if (squaredArea < Real(1e-8)) return NO_HIT;
		normal *= Real(1) / std::sqrt(squaredArea);

		Real distance = glm::dot(start - corner, normal);
		if (distance < Real(0))
		{
			normal = -normal;
			distance = -distance;
		}

		const Real speed = -glm::dot(delta, normal);
		if (distance <= radius || speed <= Real(0) || distance - radius >= bestTime * speed) return NO_HIT;

		const Real time = (distance - radius) / speed;
		const Vec3 point = start + delta * time - normal * radius - corner;

		const Real lengthA = glm::dot(sideA, sideA);
		const Real lengthB = glm::dot(sideB, sideB);
		const Real mixed = glm::dot(sideA, sideB);
		const Real determinant = lengthA * lengthB - mixed * mixed;
		const Real alongA = glm::dot(point, sideA);
		const Real alongB = glm::dot(point, sideB);
		const Real coordinateA = alongA * lengthB - alongB * mixed;
		const Real coordinateB = alongB * lengthA - alongA * mixed;

		const bool inside = coordinateA >= Real(0) && coordinateA <= determinant && coordinateB >= Real(0) && coordinateB <= determinant;
		return inside ? time : NO_HIT;
	}

	// Swept capsule with a core from center - halfAxis to center + halfAxis against the hull.
	// The Minkowski sum is made of the hull at both core ends, the core at every vertex and a face per hull edge.
	inline Real castCapsuleHull(
		const HullView& hull, Vec3 center, Vec3 halfAxis, Vec3 delta, Real deltaSquaredLength,
		Real radius, Real bestTime, Real skin
	)
	{
		Real result = castHull(hull, center - halfAxis, delta, deltaSquaredLength, radius, bestTime, skin);
		result = std::fmin(result, castHull(hull, center + halfAxis, delta, deltaSquaredLength, radius, bestTime, skin));

		for (const Vec3& vertex : hull.vertices)
		{
			result = std::fmin(result, castSegment(center, delta, deltaSquaredLength, vertex - halfAxis, vertex + halfAxis, radius, bestTime, skin));
		}

		const Vec3 coreStart = center - halfAxis;
		const Vec3 coreDelta = halfAxis * Real(2);
		for (const HullEdge edge : hull.edges)
		{
			const Vec3 edgeStart = hull.vertices[edge.vertexA];
			const Vec3 edgeDelta = hull.vertices[edge.vertexB] - edgeStart;

			// The core already touches this edge.
			const SegmentParameters parameters = closestSegmentParameters(coreStart, coreDelta, edgeStart, edgeDelta);
			const Vec3 offset = coreStart + coreDelta * parameters.first - (edgeStart + edgeDelta * parameters.second);
			const Real squaredDistance = glm::dot(offset, offset);
			if (squaredDistance <= radius * radius)
			{
				if (glm::dot(offset, delta) < -skin * std::sqrt(squaredDistance)) return Real(0);
				continue;
			}

			result = std::fmin(result, castParallelogramFace(center, delta, edgeStart - halfAxis, edgeDelta, coreDelta, radius, bestTime));
		}
		return result;
	}

	// Swept capsule against a static capsule centered at the origin. 'radius' is the sum of both radii.
	inline Real castCapsuleCapsule(
		Vec3 center, Vec3 halfAxis, Vec3 staticHalfAxis, Vec3 delta, Real deltaSquaredLength,
		Real radius, Real bestTime, Real skin
	)
	{
		const Vec3 coreStart = center - halfAxis;
		const Vec3 coreDelta = halfAxis * Real(2);
		const Vec3 staticDelta = staticHalfAxis * Real(2);

		const SegmentParameters parameters = closestSegmentParameters(coreStart, coreDelta, -staticHalfAxis, staticDelta);
		const Vec3 offset = coreStart + coreDelta * parameters.first - (staticDelta * parameters.second - staticHalfAxis);
		const Real squaredDistance = glm::dot(offset, offset);
		if (squaredDistance <= radius * radius)
		{
			return glm::dot(offset, delta) < -skin * std::sqrt(squaredDistance) ? Real(0) : NO_HIT;
		}

		Real result = castParallelogramFace(center, delta, -staticHalfAxis - halfAxis, staticDelta, coreDelta, radius, bestTime);
		for (const Real side : { Real(-1), Real(1) })
		{
			const Vec3 movingEnd = center + halfAxis * side;
			const Vec3 staticEnd = staticHalfAxis * side;
			result = std::fmin(result, castSegment(movingEnd, delta, deltaSquaredLength, -staticHalfAxis, staticHalfAxis, radius, bestTime, skin));
			result = std::fmin(result, castSegment(center, delta, deltaSquaredLength, staticEnd - halfAxis, staticEnd + halfAxis, radius, bestTime, skin));
		}
		return result;
	}

	// The static capsule moves the opposite way in the frame of a hull mover.
	inline Real castHullMoverCapsule(
		const StaticShapes& shapes, DenseIndex colliderIndex, const HullView& movingHull, const Quat& movingRotation,
		Vec3 relative, Vec3 delta, Real deltaSquaredLength, Real bestTime, Real skin
	)
	{
		const DenseIndex shapeIndex = shapes.shapeIndex[colliderIndex];
		const Quat inverseRotation = glm::conjugate(movingRotation);
		const Vec3 halfAxis = capsuleAxis(shapes.rotation[colliderIndex]) * shapes.capsuleHalfLength[shapeIndex];
		return castCapsuleHull(
			movingHull, inverseRotation * -relative, inverseRotation * halfAxis, inverseRotation * -delta, deltaSquaredLength,
			shapes.capsuleRadius[shapeIndex], bestTime, skin
		);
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
		if (type == ColliderShapeType::Capsule)
		{
			return castHullMoverCapsule(shapes, colliderIndex, moving.hull, moving.rotation, relative, delta, deltaSquaredLength, bestTime, skin);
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
		case ColliderShapeType::Capsule:
		{
			const BoxHull box{ moving.halfExtents };
			return castHullMoverCapsule(shapes, colliderIndex, box.view(), moving.rotation, relative, delta, deltaSquaredLength, bestTime, skin);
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

	// Earliest hit time of the moving capsule against static or sleeping collider 'colliderIndex'. Only hits earlier than 'bestTime' matter.
	inline Real castMovingCapsule(
		const StaticShapes& shapes, DenseIndex colliderIndex, const MovingCapsule& moving,
		Vec3 begin, Vec3 delta, Real deltaSquaredLength, Real bestTime, Real skin
	)
	{
		const Vec3 relative = begin - Vec3(shapes.posX[colliderIndex], shapes.posY[colliderIndex], shapes.posZ[colliderIndex]);

		const Real combinedExtent = moving.maxExtent + shapes.maxExtent[colliderIndex];
		if (isOutOfReach(relative, delta, deltaSquaredLength, combinedExtent, bestTime)) return NO_HIT;

		const DenseIndex shapeIndex = shapes.shapeIndex[colliderIndex];
		const Quat inverseStatic = glm::conjugate(shapes.rotation[colliderIndex]);
		switch (ColliderShapeType(shapes.type[colliderIndex]))
		{
		case ColliderShapeType::Sphere:
			// The static sphere moves the opposite way in the mover's frame.
			return castSegment(
				-relative, -delta, deltaSquaredLength, -moving.halfAxis, moving.halfAxis,
				moving.radius + shapes.sphereRadius[shapeIndex], bestTime, skin
			);
		case ColliderShapeType::Capsule:
			return castCapsuleCapsule(
				relative, moving.halfAxis,
				capsuleAxis(shapes.rotation[colliderIndex]) * shapes.capsuleHalfLength[shapeIndex],
				delta, deltaSquaredLength,
				moving.radius + shapes.capsuleRadius[shapeIndex], bestTime, skin
			);
		case ColliderShapeType::Box:
		{
			const BoxHull box{ Vec3(shapes.boxHalfWidth[shapeIndex], shapes.boxHalfHeight[shapeIndex], shapes.boxHalfDepth[shapeIndex]) };
			return castCapsuleHull(
				box.view(), inverseStatic * relative, inverseStatic * moving.halfAxis, inverseStatic * delta, deltaSquaredLength,
				moving.radius, bestTime, skin
			);
		}
		case ColliderShapeType::Polyhedron:
			return castCapsuleHull(
				shapes.polyhedra[shapeIndex].view(), inverseStatic * relative, inverseStatic * moving.halfAxis, inverseStatic * delta,
				deltaSquaredLength, moving.radius, bestTime, skin
			);
		default:
			return NO_HIT;
		}
	}
}
