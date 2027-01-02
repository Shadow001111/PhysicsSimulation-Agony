#pragma once
#include "Common.h"
#include "PS_AGONY3D/Geometry/HullQueries.h"
#include "PS_AGONY3D/Geometry/SegmentQueries.h"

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

	// Ray against the box segment along 'axis' through 'corner', inflated by 'radius'. The start must be outside.
	__forceinline Real castBoxEdge(Vec3 start, Vec3 delta, Real deltaSquaredLength, Vec3 corner, int axis, Real halfLength, Real radius, Real bestTime)
	{
		const int u = (axis + 1) % 3;
		const int v = (axis + 2) % 3;
		const Real startU = start[u] - corner[u];
		const Real startV = start[v] - corner[v];

		// Side of the cylinder.
		Real result = NO_HIT;
		const Real a = delta[u] * delta[u] + delta[v] * delta[v];
		const Real b = startU * delta[u] + startV * delta[v];
		const Real c = startU * startU + startV * startV - radius * radius;
		if (c > Real(0) && b < Real(0))
		{
			const Real discriminant = b * b - a * c;
			if (discriminant >= Real(0))
			{
				const Real time = c / (std::sqrt(discriminant) - b);
				if (time < bestTime && std::fabs(start[axis] + delta[axis] * time) <= halfLength)
				{
					result = time;
				}
			}
		}

		// Rounded ends.
		for (const Real end : { -halfLength, halfLength })
		{
			Vec3 center = corner;
			center[axis] = end;
			result = std::fmin(result, castSphere(start - center, delta, deltaSquaredLength, radius, bestTime, NO_INSIDE_HIT));
		}
		return result;
	}

	// Ray against the box grown by 'radius' (rounded box).
	inline Real castBox(Vec3 start, Vec3 delta, Real deltaSquaredLength, Vec3 halfExtents, Real radius, Real bestTime, Real skin)
	{
		// Start inside: the direction out of the box (nearest face when the start is in the box itself) decides.
		const Vec3 offset = start - glm::clamp(start, -halfExtents, halfExtents);
		const Real squaredDistance = glm::dot(offset, offset);
		if (squaredDistance <= radius * radius)
		{
			if (squaredDistance > Real(0))
			{
				return glm::dot(offset, delta) < -skin * std::sqrt(squaredDistance) ? Real(0) : NO_HIT;
			}
			const Vec3 gap = glm::abs(start) - halfExtents;
			int face = gap.x >= gap.y ? 0 : 1;
			if (gap.z > gap[face]) face = 2;
			return delta[face] * std::copysign(Real(1), start[face]) < -skin ? Real(0) : NO_HIT;
		}

		// Slab entry time of the inflated box.
		Real entryTime = Real(0);
		for (int axis = 0; axis < 3; axis++)
		{
			const Real gap = std::fabs(start[axis]) - (halfExtents[axis] + radius);
			if (gap <= Real(0)) continue;

			const Real approach = -delta[axis] * std::copysign(Real(1), start[axis]);
			if (approach <= Real(0) || gap >= bestTime * approach) return NO_HIT;
			entryTime = std::fmax(entryTime, gap / approach);
		}

		const Vec3 entry = start + delta * entryTime;
		Vec3 corner{ 0 };
		int outsideCount = 0;
		int insideAxis = 0;
		for (int axis = 0; axis < 3; axis++)
		{
			// Outside the inflated box (with rounding slack): the slabs never overlap.
			if (std::fabs(entry[axis]) > (halfExtents[axis] + radius) * Real(1.0001)) return NO_HIT;
			corner[axis] = std::copysign(halfExtents[axis], entry[axis]);
			if (std::fabs(entry[axis]) > halfExtents[axis]) outsideCount++;
			else insideAxis = axis;
		}

		if (outsideCount <= 1) return entryTime; // Face region.

		// Edge region: that edge decides. Corner region: the three edges of the corner.
		if (outsideCount == 2)
		{
			return castBoxEdge(start, delta, deltaSquaredLength, corner, insideAxis, halfExtents[insideAxis], radius, bestTime);
		}
		Real result = NO_HIT;
		for (int axis = 0; axis < 3; axis++)
		{
			result = std::fmin(result, castBoxEdge(start, delta, deltaSquaredLength, corner, axis, halfExtents[axis], radius, bestTime));
		}
		return result;
	}

	// Ray against the side of the cylinder around a segment. The start must be outside.
	__forceinline Real castSegmentSide(Vec3 start, Vec3 delta, Vec3 segmentStart, Vec3 segmentEnd, Real radius, Real bestTime)
	{
		const Vec3 axis = segmentEnd - segmentStart;
		const Real squaredLength = glm::dot(axis, axis);
		const Vec3 relative = start - segmentStart;
		const Vec3 sideStart = relative - axis * (glm::dot(relative, axis) / squaredLength);
		const Vec3 sideDelta = delta - axis * (glm::dot(delta, axis) / squaredLength);

		const Real a = glm::dot(sideDelta, sideDelta);
		const Real b = glm::dot(sideStart, sideDelta);
		const Real c = glm::dot(sideStart, sideStart) - radius * radius;
		if (c <= Real(0) || b >= Real(0)) return NO_HIT;

		const Real discriminant = b * b - a * c;
		if (discriminant < Real(0)) return NO_HIT;

		const Real time = c / (std::sqrt(discriminant) - b);
		const Real along = glm::dot(relative + delta * time, axis);
		return time < bestTime && along >= Real(0) && along <= squaredLength ? time : NO_HIT;
	}

	// Ray against the segment grown by 'radius' (capsule).
	inline Real castSegment(
		Vec3 start, Vec3 delta, Real deltaSquaredLength, Vec3 segmentStart, Vec3 segmentEnd,
		Real radius, Real bestTime, Real skin
	)
	{
		const Vec3 axis = segmentEnd - segmentStart;
		const Vec3 offset = start - (segmentStart + axis * closestSegmentParameter(segmentStart, axis, start));
		const Real squaredDistance = glm::dot(offset, offset);
		if (squaredDistance <= radius * radius)
		{
			return glm::dot(offset, delta) < -skin * std::sqrt(squaredDistance) ? Real(0) : NO_HIT;
		}

		Real result = castSphere(start - segmentStart, delta, deltaSquaredLength, radius, bestTime, NO_INSIDE_HIT);
		result = std::fmin(result, castSphere(start - segmentEnd, delta, deltaSquaredLength, radius, bestTime, NO_INSIDE_HIT));
		if (glm::dot(axis, axis) > Real(0))
		{
			result = std::fmin(result, castSegmentSide(start, delta, segmentStart, segmentEnd, radius, bestTime));
		}
		return result;
	}

	// Ray against the hull grown by 'radius' (rounded hull).
	inline Real castHull(const HullView& hull, Vec3 start, Vec3 delta, Real deltaSquaredLength, Real radius, Real bestTime, Real skin)
	{
		// Start inside: the direction out of the hull decides.
		uint32_t startFace;
		const Real separation = findMaxSeparation(hull, start, startFace);
		if (separation <= Real(0))
		{
			return glm::dot(hull.planes[startFace].normal, delta) < -skin ? Real(0) : NO_HIT;
		}
		if (separation <= radius)
		{
			const HullClosestPoint closest = findClosestPoint(hull, start);
			if (closest.squaredDistance <= radius * radius)
			{
				return glm::dot(start - closest.point, delta) < -skin * std::sqrt(closest.squaredDistance) ? Real(0) : NO_HIT;
			}
		}

		Real entryTime;
		uint32_t entryFace;
		if (!clipRayByPlanes(hull, start, delta, radius, bestTime, entryTime, entryFace)) return NO_HIT;
		if (entryTime > Real(0) && isInsideFace(hull, entryFace, start + delta * entryTime)) return entryTime; // Face region.

		// Edge or corner region.
		Real result = NO_HIT;
		for (const HullEdge edge : hull.edges)
		{
			result = std::fmin(result, castSegmentSide(start, delta, hull.vertices[edge.vertexA], hull.vertices[edge.vertexB], radius, bestTime));
		}
		for (const Vec3& vertex : hull.vertices)
		{
			result = std::fmin(result, castSphere(start - vertex, delta, deltaSquaredLength, radius, bestTime, NO_INSIDE_HIT));
		}
		return result;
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
		case ColliderShapeType::Box:
		{
			const Vec3 halfExtents{ shapes.boxHalfWidth[shapeIndex], shapes.boxHalfHeight[shapeIndex], shapes.boxHalfDepth[shapeIndex] };
			result = castBox(startLocal, deltaLocal, deltaSquaredLength, halfExtents, coreRadius, bestTime, skin);
			break;
		}
		case ColliderShapeType::Polyhedron:
			result = castHull(shapes.polyhedra[shapeIndex].view(), startLocal, deltaLocal, deltaSquaredLength, coreRadius, bestTime, skin);
			break;
		case ColliderShapeType::Capsule:
		{
			const Vec3 halfAxis{ Real(0), shapes.capsuleHalfLength[shapeIndex], Real(0) };
			result = castSegment(
				startLocal, deltaLocal, deltaSquaredLength, -halfAxis, halfAxis,
				shapes.capsuleRadius[shapeIndex] + coreRadius, bestTime, skin
			);
			break;
		}
		default: __builtin_unreachable();
		}
		return result;
	}
}